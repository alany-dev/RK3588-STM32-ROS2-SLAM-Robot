from __future__ import annotations

import base64
import contextlib
import hashlib
import hmac
import os
import secrets
import tempfile
from pathlib import Path
from typing import Any

import jwt

from .config import Settings
from .protocol import PAIRABLE_ROLES

PAIRING_ALPHABET = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789"


def generate_pairing_code() -> str:
  raw = "".join(secrets.choice(PAIRING_ALPHABET) for _ in range(8))
  return f"{raw[:4]}-{raw[4:]}"


def normalize_pairing_code(code: str) -> str:
  return "".join(ch for ch in code.strip().upper() if ch.isalnum())


def device_challenge() -> str:
  return secrets.token_hex(16)


def device_signature(secret: str, device_id: str, endpoint: str, challenge: str) -> str:
  message = f"{device_id}:{endpoint}:{challenge}".encode("utf-8")
  return hmac.new(secret.encode("utf-8"), message, hashlib.sha256).hexdigest()


def verify_device_signature(
  secret: str, device_id: str, endpoint: str, challenge: str, signature: str
) -> bool:
  expected = device_signature(secret, device_id, endpoint, challenge)
  return hmac.compare_digest(expected, signature.lower())


def issue_session_token(settings: Settings, session: Any, now: float) -> tuple[str, int]:
  issued_at = int(now)
  expires_at = issued_at + settings.jwt_ttl_seconds
  payload = {
    "sub": session.sid,
    "sid": session.sid,
    "robot_id": session.robot_id,
    "role": session.role,
    "device_id": session.device_id,
    "endpoint": session.endpoint,
    "ver": session.version,
    "iat": issued_at,
    "exp": expires_at,
    "jti": secrets.token_urlsafe(8),
  }
  token = jwt.encode(payload, settings.jwt_secret, algorithm="HS256")
  return token, expires_at


def decode_claims(settings: Settings, token: str) -> dict[str, Any] | None:
  try:
    payload = jwt.decode(
      token,
      settings.jwt_secret,
      algorithms=["HS256"],
      options={
        "verify_exp": False,
        "verify_iat": False,
        "verify_nbf": False,
        "require": ["sid", "robot_id", "role", "ver", "exp"],
      },
    )
  except jwt.PyJWTError:
    return None
  if not isinstance(payload, dict):
    return None
  return payload


def turn_credentials(settings: Settings, session_id: str, now: float) -> dict[str, Any]:
  expires_at = int(now) + settings.turn_ttl_seconds
  username = f"{expires_at}:{session_id}"
  digest = hmac.new(
    settings.turn_static_auth_secret.encode("utf-8"),
    username.encode("utf-8"),
    hashlib.sha1,
  ).digest()
  credential = base64.b64encode(digest).decode("ascii")
  return {"username": username, "credential": credential, "expires_at": expires_at}


def ice_servers(settings: Settings, session_id: str, now: float) -> list[dict[str, Any]]:
  credentials = turn_credentials(settings, session_id, now)
  host = settings.turn_host
  udp_port = settings.turn_udp_port
  tls_port = settings.turn_tls_port
  stun_url = f"stun:{host}:{udp_port}"
  turn_urls = [
    f"turn:{host}:{udp_port}?transport=udp",
    f"turn:{host}:{udp_port}?transport=tcp",
    f"turns:{host}:{tls_port}?transport=tcp",
  ]
  return [
    {"urls": [stun_url]},
    {
      "urls": turn_urls,
      "username": credentials["username"],
      "credential": credentials["credential"],
    },
  ]


def validate_pairing_role(role: str) -> bool:
  return role in PAIRABLE_ROLES


def write_private_file(path: str | None, text: str) -> None:
  if not path:
    return
  target = Path(path)
  target.parent.mkdir(parents=True, exist_ok=True)
  fd, tmp_name = tempfile.mkstemp(prefix=".tmp-", dir=str(target.parent))
  try:
    os.fchmod(fd, 0o600)
    with os.fdopen(fd, "w", encoding="utf-8") as handle:
      handle.write(text)
    os.replace(tmp_name, target)
    os.chmod(target, 0o600)
  except BaseException:
    with contextlib.suppress(OSError):
      os.unlink(tmp_name)
    raise


def delete_private_file(path: str | None) -> None:
  if not path:
    return
  with contextlib.suppress(FileNotFoundError):
    Path(path).unlink()
