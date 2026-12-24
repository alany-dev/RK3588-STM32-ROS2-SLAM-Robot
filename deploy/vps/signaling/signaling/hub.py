from __future__ import annotations

import secrets
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any, Callable

from .auth import (
  decode_claims,
  delete_private_file,
  generate_pairing_code,
  ice_servers,
  issue_session_token,
  normalize_pairing_code,
  validate_pairing_role,
  write_private_file,
)
from .config import DeviceConfig, Settings
from .protocol import ENDPOINTS, RELAY_TYPES, ROLES


def iso(timestamp: float) -> str:
  return datetime.fromtimestamp(timestamp, tz=timezone.utc).isoformat()


@dataclass
class Session:
  sid: str
  kind: str
  role: str | None
  robot_id: str
  ws: Any
  connected_at: float
  last_seen: float
  device_id: str | None = None
  endpoint: str | None = None
  version: int = 0
  token_exp: float = 0.0
  last_ping_at: float = 0.0
  last_pong_at: float = 0.0
  active: bool = True

  def public_dict(self) -> dict[str, Any]:
    data: dict[str, Any] = {
      "session_id": self.sid,
      "kind": self.kind,
      "role": self.role,
      "robot_id": self.robot_id,
      "connected_at": iso(self.connected_at),
      "last_seen": iso(self.last_seen),
    }
    if self.kind == "device":
      data["device_id"] = self.device_id
      data["endpoint"] = self.endpoint
    return data


@dataclass
class PairingCode:
  code: str
  role: str
  expires_at: float
  revoked: bool = False


class AuthLimiter:
  def __init__(self, max_failures: int, window_seconds: float = 60.0) -> None:
    self.max_failures = max_failures
    self.window_seconds = window_seconds
    self._failures: dict[str, list[float]] = {}

  def _prune(self, key: str, now: float) -> list[float]:
    failures = [
      stamp for stamp in self._failures.get(key, []) if stamp > now - self.window_seconds
    ]
    if failures:
      self._failures[key] = failures
    else:
      self._failures.pop(key, None)
    return failures

  def allow(self, key: str, now: float) -> bool:
    return len(self._prune(key, now)) < self.max_failures

  def fail(self, key: str, now: float) -> None:
    failures = self._prune(key, now)
    failures.append(now)
    self._failures[key] = failures

  def clear(self, key: str) -> None:
    self._failures.pop(key, None)


class Hub:
  def __init__(self, settings: Settings, clock: Callable[[], float] = time.time) -> None:
    self.settings = settings
    self.clock = clock
    self.sessions: dict[str, Session] = {}
    self.endpoints: dict[str, Session] = {}
    self.pairing_codes: dict[str, PairingCode] = {}
    self.admin_paired = False
    self.limiter = AuthLimiter(settings.auth_failures_per_minute)
    self._last_endpoint_status: dict[str, bool] = {
      endpoint: False for endpoint in ENDPOINTS
    }

  # --- pairing codes -------------------------------------------------
  def _new_code(self, role: str, now: float, ttl: int) -> PairingCode:
    code = generate_pairing_code()
    while normalize_pairing_code(code) in self.pairing_codes:
      code = generate_pairing_code()
    entry = PairingCode(code=code, role=role, expires_at=now + ttl)
    self.pairing_codes[normalize_pairing_code(code)] = entry
    return entry

  def create_pairing_code(
    self, role: str, *, now: float | None = None, ttl: int | None = None
  ) -> PairingCode:
    now = self.clock() if now is None else now
    if not validate_pairing_role(role):
      raise ValueError("role must be operator or viewer")
    ttl = self.settings.pairing_code_ttl_seconds if ttl is None else ttl
    return self._new_code(role, now, ttl)

  def ensure_admin_code(self, now: float | None = None) -> PairingCode | None:
    now = self.clock() if now is None else now
    if self.admin_paired:
      return None
    for entry in self.pairing_codes.values():
      if entry.role == "admin" and not entry.revoked and entry.expires_at > now:
        return entry
    entry = self._new_code("admin", now, self.settings.admin_pairing_code_ttl_seconds)
    self._write_admin_code_file(entry)
    return entry

  def _write_admin_code_file(self, entry: PairingCode) -> None:
    path = self.settings.admin_pairing_code_file
    if not path:
      return
    body = (
      "ROBOT WEBRTC ADMIN PAIRING CODE\n"
      f"code: {entry.code}\n"
      f"expires_at: {iso(entry.expires_at)}\n"
      "Use this single-use code once on the console login screen.\n"
    )
    write_private_file(path, body)

  def get_valid_pairing_code(self, code: str, now: float) -> PairingCode | None:
    key = normalize_pairing_code(code)
    entry = self.pairing_codes.get(key)
    if entry is None:
      return None
    if entry.revoked or now >= entry.expires_at:
      self.pairing_codes.pop(key, None)
      return None
    return entry

  def revoke_pairing_code(self, code: str) -> bool:
    key = normalize_pairing_code(code)
    entry = self.pairing_codes.pop(key, None)
    if entry is None:
      return False
    entry.revoked = True
    if entry.role == "admin":
      delete_private_file(self.settings.admin_pairing_code_file)
    return True

  def purge_expired_codes(self, now: float) -> None:
    for key, entry in list(self.pairing_codes.items()):
      if entry.revoked or now >= entry.expires_at:
        self.pairing_codes.pop(key, None)
        if entry.role == "admin":
          delete_private_file(self.settings.admin_pairing_code_file)

  def list_pairing_codes(self, now: float) -> list[PairingCode]:
    self.purge_expired_codes(now)
    return list(self.pairing_codes.values())

  # --- sessions -------------------------------------------------------
  def browser_session_count(self, role: str | None = None) -> int:
    return sum(
      1
      for s in self.sessions.values()
      if s.kind == "browser" and s.active and (role is None or s.role == role)
    )

  def _create_browser_session(self, role: str, ws: Any, now: float) -> Session:
    session = Session(
      sid=secrets.token_hex(16),
      kind="browser",
      role=role,
      robot_id=self.settings.robot_id,
      ws=ws,
      connected_at=now,
      last_seen=now,
      last_ping_at=now,
      last_pong_at=now,
    )
    self.sessions[session.sid] = session
    return session

  def authenticate_browser(
    self, ws: Any, now: float, *, pairing_code: str | None = None, token: str | None = None
  ) -> tuple[Session | None, str | None, str | None, float]:
    """Authenticate a browser; returns (session, token, error_code, token_expires_at)."""
    if pairing_code is not None:
      entry = self.get_valid_pairing_code(pairing_code, now)
      if entry is None:
        return None, None, "unauthorized", 0.0
      if entry.role == "viewer" and self.browser_session_count("viewer") >= self.settings.max_viewers:
        return None, None, "busy", 0.0
      if entry.role == "operator" and self.browser_session_count("operator") >= self.settings.max_operators:
        return None, None, "busy", 0.0
      # Single use: consume only after the capacity check passes.
      self.pairing_codes.pop(normalize_pairing_code(pairing_code), None)
      role = entry.role
      if role == "admin":
        if self.admin_paired:
          return None, None, "unauthorized", 0.0
        self.admin_paired = True
        delete_private_file(self.settings.admin_pairing_code_file)
      session = self._create_browser_session(role, ws, now)
      token_value, expires_at = issue_session_token(self.settings, session, now)
      session.token_exp = expires_at
      return session, token_value, None, expires_at

    if token is not None:
      claims = decode_claims(self.settings, token)
      if claims is None:
        return None, None, "unauthorized", 0.0
      if now >= float(claims.get("exp", 0)):
        return None, None, "session_expired", 0.0
      session = self.session_for_claims(claims)
      if session is None or session.kind != "browser":
        return None, None, "unauthorized", 0.0
      if session.ws is not None and session.ws is not ws:
        # A browser session is bound to one live WebSocket.
        return None, None, "unauthorized", 0.0
      session.ws = ws
      session.last_seen = now
      session.last_ping_at = now
      session.last_pong_at = now
      return session, token, None, session.token_exp

    return None, None, "unauthorized", 0.0

  def session_for_claims(self, claims: dict[str, Any] | None) -> Session | None:
    if not isinstance(claims, dict):
      return None
    session = self.sessions.get(claims.get("sid"))
    if session is None or not session.active or session.kind != "browser":
      return None
    if session.version != claims.get("ver"):
      return None
    if session.robot_id != claims.get("robot_id"):
      return None
    if session.role != claims.get("role"):
      return None
    if session.device_id != claims.get("device_id"):
      return None
    if session.endpoint != claims.get("endpoint"):
      return None
    return session

  def refresh_session_token(
    self, session: Session, token: str, now: float
  ) -> tuple[str | None, str | None, float]:
    if session.kind != "browser" or not session.active:
      return None, "unauthorized", 0.0
    if now >= session.token_exp:
      return None, "session_expired", 0.0
    claims = decode_claims(self.settings, token)
    if claims is None or claims.get("sid") != session.sid:
      return None, "unauthorized", 0.0
    if self.session_for_claims(claims) is not session:
      return None, "unauthorized", 0.0
    new_token, expires_at = issue_session_token(self.settings, session, now)
    session.token_exp = expires_at
    return new_token, None, expires_at

  def create_device_session(
    self, device: DeviceConfig, ws: Any, now: float
  ) -> tuple[Session, Session | None]:
    old = self.endpoints.get(device.endpoint)
    if old is not None:
      old.active = False
      self.sessions.pop(old.sid, None)
    session = Session(
      sid=secrets.token_hex(16),
      kind="device",
      role=None,
      robot_id=self.settings.robot_id,
      ws=ws,
      connected_at=now,
      last_seen=now,
      device_id=device.device_id,
      endpoint=device.endpoint,
      last_ping_at=now,
      last_pong_at=now,
    )
    self.sessions[session.sid] = session
    self.endpoints[device.endpoint] = session
    return session, old

  def remove_session(self, sid: str) -> Session | None:
    session = self.sessions.pop(sid, None)
    if session is None:
      return None
    session.active = False
    if session.kind == "device" and self.endpoints.get(session.endpoint) is session:
      self.endpoints.pop(session.endpoint, None)
    return session

  def _endpoint_online(self, endpoint: str, now: float) -> bool:
    session = self.endpoints.get(endpoint)
    if session is None or not session.active:
      return False
    return now - session.last_seen <= self.settings.endpoint_offline_seconds

  def endpoint_statuses(self, now: float | None = None) -> list[dict[str, Any]]:
    now = self.clock() if now is None else now
    return [
      {"endpoint": endpoint, "online": self._endpoint_online(endpoint, now)}
      for endpoint in ENDPOINTS
    ]

  # --- message helpers ------------------------------------------------
  async def _send(self, ws: Any, payload: dict[str, Any]) -> bool:
    if ws is None:
      return False
    try:
      await ws.send_json(payload)
      return True
    except Exception:
      return False

  async def _close(self, ws: Any, code: int = 1008) -> None:
    if ws is None:
      return
    try:
      await ws.close(code=code)
    except Exception:
      pass

  async def send_error(
    self, ws: Any, code: str, message: str = "", *, close: bool = False
  ) -> None:
    payload: dict[str, Any] = {"type": "error", "error": code}
    if message:
      payload["message"] = message
    await self._send(ws, payload)
    if close:
      await self._close(ws)

  def ready_message(
    self, session: Session, now: float, token: str | None = None
  ) -> dict[str, Any]:
    payload: dict[str, Any] = {
      "type": "ready",
      "session_id": session.sid,
      "robot_id": session.robot_id,
      "role": session.role,
      "endpoints": self.endpoint_statuses(now),
      "ice_servers": ice_servers(self.settings, session.sid, now),
      "heartbeat_interval": self.settings.heartbeat_interval_seconds,
      "heartbeat_timeout": self.settings.heartbeat_timeout_seconds,
      "endpoint_offline_timeout": self.settings.endpoint_offline_seconds,
      "turn_ttl_seconds": self.settings.turn_ttl_seconds,
    }
    if session.kind == "browser":
      payload["token"] = token
      payload["token_expires_at"] = session.token_exp
    if session.kind == "device":
      payload["endpoint"] = session.endpoint
      payload["device_id"] = session.device_id
    return payload

  async def broadcast_endpoint_status(self, now: float, *, force: bool = False) -> None:
    statuses = self.endpoint_statuses(now)
    current = {entry["endpoint"]: entry["online"] for entry in statuses}
    if not force and current == self._last_endpoint_status:
      return
    self._last_endpoint_status = current
    payload = {
      "type": "endpoint_status",
      "robot_id": self.settings.robot_id,
      "endpoints": statuses,
    }
    for session in list(self.sessions.values()):
      if session.kind == "browser" and session.active:
        await self._send(session.ws, payload)

  # --- relay ----------------------------------------------------------
  def relay(
    self, session: Session, message: dict[str, Any], now: float
  ) -> tuple[Session | None, dict[str, Any] | None, str | None]:
    """Resolve the relay target for a session message.

    Returns (target_session, forwarded_payload, error_code).
    """
    message_type = message.get("type")
    if message_type not in RELAY_TYPES:
      return None, None, "invalid_message"
    if message_type == "ice_restart_result" and session.kind == "browser":
      # Only the robot endpoint may answer an ICE restart attempt; a browser
      # sending this type would be an unsolicited notice to the device.
      return None, None, "invalid_message"
    payload: dict[str, Any] = {}
    if message_type in {"offer", "answer"}:
      sdp = message.get("sdp")
      if not isinstance(sdp, str) or not sdp.strip():
        return None, None, "invalid_message"
      payload["sdp"] = sdp
    elif message_type == "candidate":
      if "candidate" not in message:
        return None, None, "invalid_message"
      payload["candidate"] = message["candidate"]
    if "mid" in message and isinstance(message["mid"], str):
      payload["mid"] = message["mid"]
    if message_type == "offer" and message.get("ice_restart") is True:
      payload["ice_restart"] = True
    if isinstance(message.get("reason"), str):
      payload["reason"] = message["reason"]
    if isinstance(message.get("fallback"), str):
      payload["fallback"] = message["fallback"]
    if isinstance(message.get("ok"), bool):
      payload["ok"] = message["ok"]
    max_viewers = message.get("max_viewers")
    if isinstance(max_viewers, int) and not isinstance(max_viewers, bool):
      payload["max_viewers"] = max_viewers
    if session.kind == "browser":
      endpoint = message.get("endpoint")
      if endpoint not in ENDPOINTS:
        return None, None, "invalid_message"
      target = self.endpoints.get(endpoint)
      if target is None or not target.active or not self._endpoint_online(endpoint, now):
        return None, None, "endpoint_offline"
      forwarded: dict[str, Any] = {
        "type": message_type,
        "session_id": session.sid,
        "robot_id": session.robot_id,
        "endpoint": endpoint,
        "role": session.role,
        **payload,
      }
    else:
      target_sid = message.get("session_id")
      if not isinstance(target_sid, str) or not target_sid:
        return None, None, "invalid_message"
      target = self.sessions.get(target_sid)
      if target is None or not target.active or target.kind != "browser":
        return None, None, "not_found"
      forwarded = {
        "type": message_type,
        "session_id": target.sid,
        "robot_id": session.robot_id,
        "endpoint": session.endpoint,
        "role": target.role,
        **payload,
      }
    return target, forwarded, None

  # --- lifecycle ------------------------------------------------------
  async def close_session_with_error(
    self, session: Session, code: str, message: str = ""
  ) -> None:
    if not session.active:
      return
    session.active = False
    await self.send_error(session.ws, code, message, close=True)
    self.remove_session(session.sid)
    if session.kind == "device":
      await self.broadcast_endpoint_status(self.clock())

  async def tick(self, now: float | None = None) -> None:
    now = self.clock() if now is None else now
    for session in list(self.sessions.values()):
      if not session.active:
        continue
      if session.kind == "browser" and session.token_exp and now >= session.token_exp:
        await self.close_session_with_error(session, "session_expired", "session token expired")
        continue
      if now - session.last_pong_at > self.settings.heartbeat_timeout_seconds:
        await self.close_session_with_error(session, "timeout", "heartbeat timeout")
        continue
    # Let browsers learn about endpoint online/offline changes before any ping,
    # so a status transition is not queued behind a heartbeat probe.
    await self.broadcast_endpoint_status(now)
    for session in list(self.sessions.values()):
      if not session.active:
        continue
      if now - session.last_ping_at >= self.settings.heartbeat_interval_seconds:
        session.last_ping_at = now
        await self._send(session.ws, {"type": "ping", "ts": int(now)})
    self.purge_expired_codes(now)
    self.ensure_admin_code(now)

  # --- admin actions --------------------------------------------------
  async def update_role(self, session: Session, role: str, now: float | None = None) -> None:
    now = self.clock() if now is None else now
    if role not in ROLES:
      raise ValueError("invalid role")
    session.role = role
    session.version += 1
    token, expires_at = issue_session_token(self.settings, session, now)
    session.token_exp = expires_at
    await self._send(session.ws, self.ready_message(session, now, token))

  async def kick_session(self, session: Session) -> None:
    session.version += 1
    await self.send_error(session.ws, "forbidden", "kicked by admin", close=True)
    self.remove_session(session.sid)

  # --- command dispatch from websocket --------------------------------
  async def handle_command(
    self, session: Session, message: dict[str, Any], now: float
  ) -> None:
    message_type = message.get("type")
    if message_type == "auth":
      if session.kind != "browser":
        await self.send_error(session.ws, "invalid_message", "device sessions cannot re-authenticate")
        return
      presented = message.get("session_token")
      if not isinstance(presented, str):
        await self.send_error(session.ws, "invalid_message", "auth requires session_token")
        return
      token, error, _ = self.refresh_session_token(session, presented, now)
      if error is not None or token is None:
        await self.send_error(session.ws, error or "unauthorized")
        return
      await self._send(session.ws, self.ready_message(session, now, token))
      return
    if message_type in RELAY_TYPES:
      target, forwarded, error = self.relay(session, message, now)
      if error is not None:
        await self.send_error(session.ws, error)
        return
      assert target is not None and forwarded is not None
      if not await self._send(target.ws, forwarded):
        if session.kind == "browser":
          await self.send_error(session.ws, "endpoint_offline")
        else:
          await self.send_error(session.ws, "not_found")
      return
    await self.send_error(
      session.ws, "invalid_message", f"unsupported message type: {message_type!r}"
    )
