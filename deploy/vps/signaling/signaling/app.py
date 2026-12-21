from __future__ import annotations

import asyncio
import json
import os
import time
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any, Callable

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from .auth import (
  decode_claims,
  device_challenge,
  validate_pairing_role,
  verify_device_signature,
)
from .config import Settings, default_web_root
from .hub import Hub, Session, iso
from .protocol import ENDPOINTS, PROTOCOL_VERSION, RELAY_TYPES, ROLES


class PairingCodeRequest(BaseModel):
  role: str = Field(..., description="operator or viewer")


class RoleRequest(BaseModel):
  role: str


class RevokeCodeRequest(BaseModel):
  code: str


def create_app(
  settings: Settings | None = None,
  *,
  clock: Callable[[], float] = time.time
) -> FastAPI:
  if settings is None:
    settings = Settings.from_env()
  hub = Hub(settings, clock)

  @asynccontextmanager
  async def lifespan(_app: FastAPI):
    hub.ensure_admin_code(clock())
    stop = asyncio.Event()

    async def housekeeping() -> None:
      while not stop.is_set():
        await asyncio.sleep(1.0)
        try:
          await hub.tick(clock())
        except Exception:
          # Housekeeping must not die because one peer vanished mid-close.
          pass

    task = asyncio.create_task(housekeeping())
    try:
      yield
    finally:
      stop.set()
      task.cancel()
      try:
        await task
      except asyncio.CancelledError:
        pass
      for session in list(hub.sessions.values()):
        await hub._close(session.ws)
      hub.sessions.clear()
      hub.endpoints.clear()

  app = FastAPI(title="robot-webrtc-signaling", lifespan=lifespan)
  app.state.settings = settings
  app.state.hub = hub
  app.state.clock = clock
  app.add_middleware(
    CORSMiddleware,
    allow_origins=list(settings.allowed_origins),
    allow_methods=["GET", "POST"],
    allow_headers=["*"],
  )

  def _session_from_token(token: str) -> tuple[Session | None, dict[str, Any] | None, JSONResponse | None]:
    now = clock()
    claims = decode_claims(settings, token)
    if claims is None:
      return None, None, JSONResponse({"error": "unauthorized"}, status_code=401)
    if now >= float(claims.get("exp", 0)):
      return None, None, JSONResponse({"error": "session_expired"}, status_code=401)
    session = hub.session_for_claims(claims)
    if session is None:
      return None, None, JSONResponse({"error": "unauthorized"}, status_code=401)
    return session, claims, None

  def _require_session_role(
    token: str, allowed: set[str]
  ) -> tuple[Session | None, JSONResponse | None]:
    session, _, error = _session_from_token(token)
    if error is not None:
      return None, error
    assert session is not None
    if session.role not in allowed:
      return None, JSONResponse({"error": "forbidden"}, status_code=403)
    return session, None

  @app.get("/healthz")
  async def healthz() -> dict[str, Any]:
    return {"status": "ok", "robot_id": settings.robot_id}

  @app.get("/api/session")
  async def session_status(token: str) -> JSONResponse:
    session, _, error = _session_from_token(token)
    if error is not None:
      return error
    assert session is not None
    return JSONResponse(hub.ready_message(session, clock(), token))

  @app.get("/api/status")
  async def status(token: str = "") -> JSONResponse:
    session, _, error = _session_from_token(token)
    if error is not None:
      return error
    assert session is not None
    return JSONResponse(
      {
        "robot_id": settings.robot_id,
        "endpoints": hub.endpoint_statuses(clock()),
        "admin_paired": hub.admin_paired,
      }
    )

  @app.get("/api/admin/sessions")
  async def list_sessions(token: str) -> JSONResponse:
    _, error = _require_session_role(token, {"admin"})
    if error is not None:
      return error
    return JSONResponse(
      {"sessions": [s.public_dict() for s in hub.sessions.values() if s.active]}
    )

  @app.get("/api/admin/pairing-codes")
  async def list_pairing_codes(token: str) -> JSONResponse:
    _, error = _require_session_role(token, {"admin"})
    if error is not None:
      return error
    return JSONResponse(
      {
        "codes": [
          {"code": p.code, "role": p.role, "expires_at": iso(p.expires_at)}
          for p in hub.list_pairing_codes(clock())
        ]
      }
    )

  @app.post("/api/admin/pairing-codes")
  async def create_pairing_code(token: str, body: PairingCodeRequest) -> JSONResponse:
    _, error = _require_session_role(token, {"admin"})
    if error is not None:
      return error
    if not validate_pairing_role(body.role):
      return JSONResponse({"error": "invalid_message"}, status_code=400)
    entry = hub.create_pairing_code(body.role, now=clock())
    return JSONResponse(
      {
        "code": entry.code,
        "role": entry.role,
        "expires_at": iso(entry.expires_at),
        "qr_payload": json.dumps(
          {"type": "pairing_code", "code": entry.code, "role": entry.role}
        ),
      }
    )

  @app.post("/api/admin/pairing-codes/revoke")
  async def revoke_pairing_code(token: str, body: RevokeCodeRequest) -> JSONResponse:
    _, error = _require_session_role(token, {"admin"})
    if error is not None:
      return error
    if not hub.revoke_pairing_code(body.code):
      return JSONResponse({"error": "not_found"}, status_code=404)
    return JSONResponse({"revoked": True})

  @app.post("/api/admin/sessions/{session_id}/role")
  async def change_role(session_id: str, token: str, body: RoleRequest) -> JSONResponse:
    _, error = _require_session_role(token, {"admin"})
    if error is not None:
      return error
    session = hub.sessions.get(session_id)
    if session is None or not session.active or session.kind != "browser":
      return JSONResponse({"error": "not_found"}, status_code=404)
    if body.role not in ROLES:
      return JSONResponse({"error": "invalid_message"}, status_code=400)
    await hub.update_role(session, body.role, clock())
    return JSONResponse({"session": session.public_dict()})

  @app.post("/api/admin/sessions/{session_id}/kick")
  async def kick_session(session_id: str, token: str) -> JSONResponse:
    _, error = _require_session_role(token, {"admin"})
    if error is not None:
      return error
    session = hub.sessions.get(session_id)
    if session is None or not session.active or session.kind != "browser":
      return JSONResponse({"error": "not_found"}, status_code=404)
    await hub.kick_session(session)
    return JSONResponse({"kicked": True})

  # --- WebSocket ------------------------------------------------------
  @app.websocket("/ws")
  async def websocket_endpoint(ws: WebSocket) -> None:
    # Browsers must come from an allowlisted origin. Native robot clients
    # authenticate with a per-device HMAC challenge and send no Origin header.
    origin = ws.headers.get("origin")
    if origin is not None and origin.rstrip("/") not in settings.allowed_origins:
      await ws.close(code=1008)
      return
    await ws.accept()
    session: Session | None = None
    issued_challenge: str | None = None
    client_key = ws.client.host if ws.client else "unknown"

    async def receive_json() -> Any:
      raw = await ws.receive_text()
      if len(raw.encode("utf-8")) > settings.max_message_bytes:
        raise ValueError("message too large")
      return json.loads(raw)

    try:
      while True:
        try:
          message = await asyncio.wait_for(
            receive_json(), timeout=settings.heartbeat_timeout_seconds
          )
        except asyncio.TimeoutError:
          now = clock()
          if session is not None:
            await hub.close_session_with_error(session, "timeout", "heartbeat timeout")
          else:
            await hub.send_error(ws, "timeout", "hello/auth timeout", close=True)
          return
        except (ValueError, json.JSONDecodeError):
          await hub.send_error(ws, "invalid_message", "expected a JSON object")
          continue

        if not isinstance(message, dict):
          await hub.send_error(ws, "invalid_message", "message must be a JSON object")
          continue
        now = clock()
        message_type = message.get("type")
        if session is not None:
          session.last_seen = now
          if message_type == "pong":
            session.last_pong_at = now
            continue

        if message_type == "ping":
          await ws.send_json({"type": "pong", "ts": message.get("ts")})
          continue

        if session is None:
          if message_type == "hello":
            issued_challenge = device_challenge()
            await ws.send_json(
              {
                "type": "hello",
                "robot_id": settings.robot_id,
                "protocol": PROTOCOL_VERSION,
                "challenge": issued_challenge,
                "heartbeat_interval": settings.heartbeat_interval_seconds,
                "heartbeat_timeout": settings.heartbeat_timeout_seconds,
              }
            )
            continue
          if message_type != "auth":
            await hub.send_error(ws, "unauthorized", "hello/auth required first", close=True)
            return
          if message.get("client") == "device":
            if not hub.limiter.allow(client_key, now):
              await hub.send_error(ws, "busy", "too many failed auth attempts", close=True)
              return
            device_id = message.get("device_id")
            endpoint = message.get("endpoint")
            challenge = message.get("challenge")
            signature = message.get("signature")
            if not isinstance(device_id, str) or endpoint not in ENDPOINTS:
              await hub.send_error(
                ws, "invalid_message", "device auth needs device_id and endpoint"
              )
              continue
            if not isinstance(challenge, str) or not isinstance(signature, str):
              await hub.send_error(
                ws, "invalid_message", "device auth needs challenge and signature"
              )
              continue
            if issued_challenge is None or challenge != issued_challenge:
              await hub.send_error(
                ws, "unauthorized", "device auth challenge was not issued to this connection",
                close=True,
              )
              return
            device = settings.device_by_id(device_id)
            if (
              device is None
              or device.endpoint != endpoint
              or not verify_device_signature(
                device.secret, device_id, endpoint, challenge, signature
              )
            ):
              hub.limiter.fail(client_key, now)
              await hub.send_error(ws, "unauthorized", "device authentication failed", close=True)
              return
            issued_challenge = None
            hub.limiter.clear(client_key)
            session, old = hub.create_device_session(device, ws, now)
            if old is not None and old.ws is not None and old.ws is not ws:
              await hub._close(old.ws)
            await ws.send_json(hub.ready_message(session, now))
            await hub.broadcast_endpoint_status(now, force=True)
            continue
          if origin is None:
            await hub.send_error(ws, "unauthorized", "browser origin required", close=True)
            return
          pairing_code = message.get("pairing_code")
          session_token = message.get("session_token")
          if pairing_code is None and session_token is None:
            await hub.send_error(
              ws, "invalid_message", "auth needs pairing_code or session_token"
            )
            continue
          if pairing_code is not None and not isinstance(pairing_code, str):
            await hub.send_error(ws, "invalid_message", "pairing_code must be a string")
            continue
          if session_token is not None and not isinstance(session_token, str):
            await hub.send_error(ws, "invalid_message", "session_token must be a string")
            continue
          if not hub.limiter.allow(client_key, now):
            await hub.send_error(ws, "busy", "too many failed auth attempts", close=True)
            return
          session, token_value, error, _ = hub.authenticate_browser(
            ws,
            now,
            pairing_code=pairing_code,
            token=session_token,
          )
          if error is not None or session is None:
            hub.limiter.fail(client_key, now)
            await hub.send_error(ws, error or "unauthorized", close=True)
            return
          hub.limiter.clear(client_key)
          await ws.send_json(hub.ready_message(session, now, token_value))
          continue

        if message_type == "hello":
          await hub.send_error(ws, "invalid_message", "already authenticated")
          continue
        if message_type == "auth":
          await hub.handle_command(session, message, now)
          if not session.active:
            return
          continue
        if message_type in RELAY_TYPES:
          await hub.handle_command(session, message, now)
          continue
        await hub.send_error(
          ws, "invalid_message", f"unsupported message type: {message_type!r}"
        )
    except WebSocketDisconnect:
      pass
    finally:
      if session is not None:
        hub.remove_session(session.sid)
        try:
          await hub.broadcast_endpoint_status(clock())
        except Exception:
          pass

  # --- static web -----------------------------------------------------
  web_root = settings.web_root or default_web_root()
  if web_root and Path(web_root).is_dir():
    app.mount("/", StaticFiles(directory=web_root, html=True), name="web")

  return app


def main() -> None:
  import uvicorn

  settings = Settings.from_env()
  uvicorn.run(
    create_app(settings),
    host=os.environ.get("SIGNALING_HOST", "0.0.0.0"),
    port=settings.port,
    proxy_headers=True,
    forwarded_allow_ips="*",
  )


if __name__ == "__main__":
  main()
