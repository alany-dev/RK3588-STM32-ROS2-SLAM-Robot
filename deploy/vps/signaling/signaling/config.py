from __future__ import annotations

import json
import os
from dataclasses import dataclass
from pathlib import Path
from urllib.parse import urlparse

from .protocol import ENDPOINTS

HEARTBEAT_INTERVAL_SECONDS = 10
HEARTBEAT_TIMEOUT_SECONDS = 30
ENDPOINT_OFFLINE_SECONDS = 15
DEFAULT_ALLOWED_ORIGINS = (
  "https://localhost:8443",
  "https://127.0.0.1:8443",
  "http://localhost:5173",
  "http://127.0.0.1:5173",
)


@dataclass(frozen=True)
class DeviceConfig:
  device_id: str
  endpoint: str
  secret: str


def _env_int(name: str, default: int) -> int:
  raw = os.environ.get(name)
  if raw is None or raw == "":
    return default
  try:
    value = int(raw)
  except ValueError as exc:
    raise ValueError(f"{name} must be an integer") from exc
  if value <= 0:
    raise ValueError(f"{name} must be positive")
  return value


def _required_env(name: str) -> str:
  value = os.environ.get(name, "").strip()
  if not value:
    raise ValueError(f"{name} is required")
  return value


def _parse_devices(raw: str, robot_id: str) -> tuple[DeviceConfig, ...]:
  try:
    items = json.loads(raw)
  except json.JSONDecodeError as exc:
    raise ValueError("SIGNALING_DEVICES must be valid JSON") from exc
  if not isinstance(items, list):
    raise ValueError("SIGNALING_DEVICES must be a JSON array")
  devices: list[DeviceConfig] = []
  seen_ids: set[str] = set()
  seen_endpoints: set[str] = set()
  for item in items:
    if not isinstance(item, dict):
      raise ValueError("SIGNALING_DEVICES entries must be objects")
    device_id = item.get("device_id")
    endpoint = item.get("endpoint")
    secret = item.get("secret")
    entry_robot_id = item.get("robot_id", robot_id)
    if not isinstance(device_id, str) or not device_id.strip():
      raise ValueError("each device needs a non-empty device_id")
    if endpoint not in ENDPOINTS:
      raise ValueError(f"device {device_id}: endpoint must be av or data")
    if not isinstance(secret, str) or not secret:
      raise ValueError(f"device {device_id}: secret is required")
    if entry_robot_id != robot_id:
      raise ValueError(f"device {device_id}: robot_id does not match SIGNALING_ROBOT_ID")
    if device_id in seen_ids:
      raise ValueError(f"duplicate device_id: {device_id}")
    if endpoint in seen_endpoints:
      raise ValueError(f"duplicate endpoint: {endpoint}")
    seen_ids.add(device_id)
    seen_endpoints.add(endpoint)
    devices.append(DeviceConfig(device_id=device_id, endpoint=endpoint, secret=secret))
  if len(seen_endpoints) != len(ENDPOINTS):
    raise ValueError("SIGNALING_DEVICES must define one av and one data endpoint")
  return tuple(devices)


def _is_loopback_host(host: str) -> bool:
  return host in {"localhost", "127.0.0.1", "::1", "[::1]"}


def validate_origin(origin: str) -> str:
  cleaned = origin.strip().rstrip("/")
  parsed = urlparse(cleaned)
  if parsed.scheme not in {"http", "https"} or not parsed.netloc:
    raise ValueError(f"invalid origin: {origin!r}")
  if parsed.path not in {"", "/"} or parsed.query or parsed.fragment:
    raise ValueError(f"origin must not contain a path: {origin!r}")
  if parsed.scheme == "http" and not _is_loopback_host(parsed.hostname or ""):
    raise ValueError(
      f"insecure HTTP origin is only allowed for localhost: {origin!r}"
    )
  return f"{parsed.scheme}://{parsed.netloc}"


def validate_settings(settings: "Settings") -> None:
  if not settings.jwt_secret:
    raise ValueError("jwt_secret is required")
  if not settings.turn_static_auth_secret:
    raise ValueError("turn_static_auth_secret is required")
  if not settings.robot_id:
    raise ValueError("robot_id is required")
  endpoints = {device.endpoint for device in settings.devices}
  if endpoints != set(ENDPOINTS):
    raise ValueError("devices must cover exactly the av and data endpoints")
  if not settings.allowed_origins:
    raise ValueError("allowed_origins must not be empty")
  for origin in settings.allowed_origins:
    validate_origin(origin)


@dataclass(frozen=True)
class Settings:
  robot_id: str
  jwt_secret: str
  turn_static_auth_secret: str
  turn_host: str
  devices: tuple[DeviceConfig, ...]
  allowed_origins: tuple[str, ...] = DEFAULT_ALLOWED_ORIGINS
  jwt_ttl_seconds: int = 900
  turn_ttl_seconds: int = 3600
  turn_realm: str = "robot.local"
  turn_udp_port: int = 3478
  turn_tls_port: int = 5349
  pairing_code_ttl_seconds: int = 300
  admin_pairing_code_ttl_seconds: int = 300
  admin_pairing_code_file: str | None = "/var/lib/signaling/admin-pairing-code"
  web_root: str | None = None
  port: int = 8000
  max_viewers: int = 4
  max_operators: int = 1
  heartbeat_interval_seconds: float = HEARTBEAT_INTERVAL_SECONDS
  heartbeat_timeout_seconds: float = HEARTBEAT_TIMEOUT_SECONDS
  endpoint_offline_seconds: float = ENDPOINT_OFFLINE_SECONDS
  auth_failures_per_minute: int = 10
  max_message_bytes: int = 1_048_576

  @classmethod
  def from_env(cls) -> "Settings":
    robot_id = os.environ.get("SIGNALING_ROBOT_ID", "robot").strip() or "robot"
    devices_raw = _required_env("SIGNALING_DEVICES")
    origins_raw = os.environ.get("SIGNALING_ALLOWED_ORIGINS")
    if origins_raw is None:
      origins = DEFAULT_ALLOWED_ORIGINS
    else:
      origins = tuple(
        validate_origin(origin)
        for origin in origins_raw.split(",")
        if origin.strip()
      )
    code_file = os.environ.get(
      "SIGNALING_ADMIN_PAIRING_CODE_FILE", "/var/lib/signaling/admin-pairing-code"
    ).strip()
    web_root = os.environ.get("SIGNALING_WEB_ROOT", "").strip() or None
    settings = cls(
      robot_id=robot_id,
      jwt_secret=_required_env("SIGNALING_JWT_SECRET"),
      turn_static_auth_secret=_required_env("TURN_STATIC_AUTH_SECRET"),
      turn_host=os.environ.get("TURN_HOST", "localhost").strip() or "localhost",
      devices=_parse_devices(devices_raw, robot_id),
      allowed_origins=origins,
      jwt_ttl_seconds=_env_int("SIGNALING_JWT_TTL_SECONDS", 900),
      turn_ttl_seconds=_env_int("TURN_TTL_SECONDS", 3600),
      turn_realm=os.environ.get("TURN_REALM", "robot.local").strip() or "robot.local",
      turn_udp_port=_env_int("TURN_UDP_PORT", 3478),
      turn_tls_port=_env_int("TURN_TLS_PORT", 5349),
      pairing_code_ttl_seconds=_env_int("SIGNALING_PAIRING_CODE_TTL_SECONDS", 300),
      admin_pairing_code_ttl_seconds=_env_int("SIGNALING_ADMIN_CODE_TTL_SECONDS", 300),
      admin_pairing_code_file=code_file or None,
      web_root=web_root,
      port=_env_int("SIGNALING_PORT", 8000),
      max_viewers=_env_int("SIGNALING_MAX_VIEWERS", 4),
      max_operators=_env_int("SIGNALING_MAX_OPERATORS", 1),
      auth_failures_per_minute=_env_int("SIGNALING_AUTH_FAILURES_PER_MINUTE", 10),
      max_message_bytes=_env_int("SIGNALING_MAX_MESSAGE_BYTES", 1_048_576),
    )
    validate_settings(settings)
    return settings

  def device_by_id(self, device_id: str) -> DeviceConfig | None:
    for device in self.devices:
      if device.device_id == device_id:
        return device
    return None


def default_web_root() -> str | None:
  repo_web = Path(__file__).resolve().parents[4] / "web"
  if repo_web.is_dir():
    return str(repo_web)
  return None
