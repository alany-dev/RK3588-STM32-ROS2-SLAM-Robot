"""Signaling protocol constants shared by server and tests."""

from __future__ import annotations

PROTOCOL_VERSION = 1

ROLES = ("viewer", "operator", "admin")
PAIRABLE_ROLES = ("viewer", "operator")
ENDPOINTS = ("av", "data")

# Message types defined by the signaling design.
MESSAGE_TYPES = (
  "hello",
  "auth",
  "ready",
  "offer",
  "answer",
  "candidate",
  "bye",
  "error",
  "ice_restart_result",
)

# Application-level heartbeat frames. WebSocket control ping/pong is not
# observable from ASGI, so 10s/30s liveness is implemented with JSON frames.
HEARTBEAT_TYPES = ("ping", "pong")

RELAY_TYPES = ("offer", "answer", "candidate", "bye", "ice_restart_result")

ERROR_CODES = frozenset(
  {
    "unauthorized",
    "forbidden",
    "busy",
    "not_found",
    "invalid_message",
    "session_expired",
    "endpoint_offline",
    "timeout",
  }
)

RELAY_FIELDS = (
  "sdp",
  "candidate",
  "mid",
  "ice_restart",
  "reason",
  "max_viewers",
  "ok",
  "fallback",
)
