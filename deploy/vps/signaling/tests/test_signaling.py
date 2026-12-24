from __future__ import annotations

import base64
import hashlib
import hmac
import json
import os
import stat
import sys
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from signaling.app import create_app  # noqa: E402
from signaling.auth import device_signature  # noqa: E402
from signaling.config import (  # noqa: E402
  DEFAULT_ALLOWED_ORIGINS,
  DeviceConfig,
  Settings,
  validate_settings,
)
from signaling.hub import Hub  # noqa: E402


class Clock:
  def __init__(self, start: float = 1_000_000.0) -> None:
    self.now = start

  def __call__(self) -> float:
    return self.now


def make_settings(tmp_path: Path, **overrides) -> Settings:
  values = dict(
    robot_id="robot",
    jwt_secret="test-jwt-secret",
    turn_static_auth_secret="test-turn-secret",
    turn_host="turn.example.com",
    devices=(
      DeviceConfig("dev-av", "av", "av-secret"),
      DeviceConfig("dev-data", "data", "data-secret"),
    ),
    allowed_origins=("https://console.example.com", "http://localhost:5173"),
    admin_pairing_code_file=str(tmp_path / "admin-code"),
    web_root=None,
  )
  values.update(overrides)
  return Settings(**values)


def make_client(tmp_path: Path, clock: Clock | None = None, **overrides):
  clock = clock or Clock()
  settings = make_settings(tmp_path, **overrides)
  app = create_app(settings, clock=clock)
  return TestClient(app, headers={"origin": "https://console.example.com"}), clock, settings


def admin_code_from_file(tmp_path: Path) -> str:
  text = (tmp_path / "admin-code").read_text(encoding="utf-8")
  for line in text.splitlines():
    if line.startswith("code:"):
      return line.split(":", 1)[1].strip()
  raise AssertionError("no admin code in file")


def recv_type(ws, wanted: str, limit: int = 12) -> dict:
  for _ in range(limit):
    message = ws.receive_json()
    if message.get("type") == wanted:
      return message
  raise AssertionError(f"no {wanted} frame")


def ws_auth(ws, code: str | None = None, token: str | None = None) -> dict:
  ws.send_json({"type": "hello"})
  hello = ws.receive_json()
  assert hello["type"] == "hello"
  assert hello["challenge"]
  if code is not None:
    ws.send_json({"type": "auth", "pairing_code": code})
  else:
    ws.send_json({"type": "auth", "session_token": token})
  ready = ws.receive_json()
  return ready


def ws_device_auth(ws, device_id: str, endpoint: str, secret: str) -> dict:
  ws.send_json({"type": "hello"})
  hello = ws.receive_json()
  signature = device_signature(secret, device_id, endpoint, hello["challenge"])
  ws.send_json(
    {
      "type": "auth",
      "client": "device",
      "device_id": device_id,
      "endpoint": endpoint,
      "challenge": hello["challenge"],
      "signature": signature,
    }
  )
  return ws.receive_json()


def test_browser_admin_bootstrap_file_and_single_use(tmp_path: Path) -> None:
  client, clock, settings = make_client(tmp_path)
  with client:
    path = tmp_path / "admin-code"
    assert path.exists()
    assert stat.S_IMODE(path.stat().st_mode) == 0o600
    code = admin_code_from_file(tmp_path)
    with client.websocket_connect("/ws") as ws:
      ready = ws_auth(ws, code=code)
      assert ready["type"] == "ready"
      assert ready["role"] == "admin"
      assert ready["session_id"]
      assert "token" in ready
      assert ready["token_expires_at"] - clock.now == 900
      assert not path.exists()
      ice = ready["ice_servers"]
      assert any("turn:turn.example.com:3478" in url for item in ice for url in item.get("urls", []))
      assert any(item.get("username") for item in ice)
    with client.websocket_connect("/ws") as ws:
      ws.send_json({"type": "hello"})
      ws.receive_json()
      ws.send_json({"type": "auth", "pairing_code": code})
      error = ws.receive_json()
      assert error["type"] == "error"
      assert error["error"] == "unauthorized"


def test_pairing_code_expiry_and_role_permissions(tmp_path: Path) -> None:
  clock = Clock()
  client, clock, settings = make_client(tmp_path, clock)
  with client:
    admin_code = admin_code_from_file(tmp_path)
    with client.websocket_connect("/ws") as admin_ws:
      admin_ready = ws_auth(admin_ws, code=admin_code)
      admin_token = admin_ready["token"]
      created = client.post(
        "/api/admin/pairing-codes",
        params={"token": admin_token},
        json={"role": "operator"},
      )
      assert created.status_code == 200
      operator_code = created.json()["code"]
      viewer_code = client.post(
        "/api/admin/pairing-codes",
        params={"token": admin_token},
        json={"role": "viewer"},
      ).json()["code"]
      forbidden = client.post(
        "/api/admin/pairing-codes",
        params={"token": admin_token},
        json={"role": "admin"},
      )
      assert forbidden.status_code == 400

      with client.websocket_connect("/ws") as op_ws:
        op_ready = ws_auth(op_ws, code=operator_code)
        assert op_ready["role"] == "operator"
        assert client.get("/api/admin/sessions", params={"token": op_ready["token"]}).status_code == 403
        with client.websocket_connect("/ws") as v_ws:
          v_ready = ws_auth(v_ws, code=viewer_code)
          assert v_ready["role"] == "viewer"
          # role change bumps version and invalidates the old token immediately
          changed = client.post(
            f"/api/admin/sessions/{v_ready['session_id']}/role",
            params={"token": admin_token},
            json={"role": "operator"},
          )
          assert changed.status_code == 200
          assert changed.json()["session"]["role"] == "operator"
          refresh = client.get(
            "/api/session", params={"token": v_ready["token"]}
          )
          assert refresh.status_code == 401
          updated_ready = v_ws.receive_json()
          assert updated_ready["type"] == "ready"
          assert updated_ready["role"] == "operator"
          new_token = updated_ready["token"]
          # stale token cannot refresh on the websocket
          v_ws.send_json({"type": "auth", "session_token": v_ready["token"]})
          err = v_ws.receive_json()
          assert err["type"] == "error"
          assert err["error"] == "unauthorized"
          # kick closes and revokes
          kicked = client.post(
            f"/api/admin/sessions/{v_ready['session_id']}/kick",
            params={"token": admin_token},
          )
          assert kicked.status_code == 200
          assert client.get("/api/session", params={"token": new_token}).status_code == 401
      # restored expiry: 5 minute pairing code
      expired_code = client.post(
        "/api/admin/pairing-codes",
        params={"token": admin_token},
        json={"role": "viewer"},
      ).json()["code"]
      clock.now += 301
      with client.websocket_connect("/ws") as ws:
        ws.send_json({"type": "hello"})
        ws.receive_json()
        ws.send_json({"type": "auth", "pairing_code": expired_code})
        err = ws.receive_json()
        assert err["error"] == "unauthorized"


def test_turn_hmac_is_derived_from_secret(tmp_path: Path) -> None:
  client, clock, settings = make_client(tmp_path)
  with client:
    with client.websocket_connect("/ws") as admin_ws:
      ready = ws_auth(admin_ws, code=admin_code_from_file(tmp_path))
      turn = [s for s in ready["ice_servers"] if s.get("username")][0]
      username = turn["username"]
      expires_at = int(username.split(":", 1)[0])
      assert expires_at - clock.now == 3600
      expected = base64.b64encode(
        hmac.new(b"test-turn-secret", username.encode(), hashlib.sha1).digest()
      ).decode()
      assert turn["credential"] == expected


def test_origin_whitelist_and_insecure_http_rejected() -> None:
  with pytest.raises(ValueError):
    from signaling.config import validate_origin

    validate_origin("http://192.168.1.10:8000")
  with pytest.raises(ValueError):
    validate_settings(
      Settings(
        robot_id="robot",
        jwt_secret="a",
        turn_static_auth_secret="b",
        turn_host="h",
        devices=(
          DeviceConfig("a", "av", "s"),
          DeviceConfig("b", "data", "s"),
        ),
        allowed_origins=("http://example.com",),
      )
    )


def test_websocket_rejects_bad_origin_and_allows_native_clients(tmp_path: Path) -> None:
  client, clock, settings = make_client(tmp_path)
  with client:
    with pytest.raises(Exception):
      with client.websocket_connect("/ws", headers={"origin": "https://evil.example"}) as ws:
        ws.receive_json()
  # Native AV/Data clients do not send an Origin header; they must still be able
  # to complete the HMAC device handshake.
  with TestClient(client.app) as native_client:
    with native_client.websocket_connect("/ws") as ws:
      ready = ws_device_auth(ws, "dev-av", "av", "av-secret")
      assert ready["type"] == "ready"
      assert ready["endpoint"] == "av"


def test_device_registration_relay_and_endpoint_offline(tmp_path: Path) -> None:
  clock = Clock()
  client, clock, settings = make_client(tmp_path, clock)
  with client:
    admin_code = admin_code_from_file(tmp_path)
    with client.websocket_connect("/ws") as admin_ws:
      ready = ws_auth(admin_ws, code=admin_code)
      assert ready["endpoints"] == [
        {"endpoint": "av", "online": False},
        {"endpoint": "data", "online": False},
      ]
      with client.websocket_connect("/ws") as av_ws:
        av_ready = ws_device_auth(av_ws, "dev-av", "av", "av-secret")
        assert av_ready["type"] == "ready"
        assert av_ready["endpoint"] == "av"
        status = admin_ws.receive_json()
        assert status["type"] == "endpoint_status"
        assert {"endpoint": "av", "online": True} in status["endpoints"]
        with client.websocket_connect("/ws") as data_ws:
          ws_device_auth(data_ws, "dev-data", "data", "data-secret")
          admin_ws.receive_json()
          # browser sends offer to av via endpoint field
          admin_ws.send_json({
            "type": "offer",
            "endpoint": "av",
            "sdp": "v=0 offer",
            "ice_restart": True,
            "mid": "0",
          })
          forwarded = av_ws.receive_json()
          assert forwarded["type"] == "offer"
          assert forwarded["endpoint"] == "av"
          assert forwarded["sdp"] == "v=0 offer"
          assert forwarded["ice_restart"] is True
          assert forwarded["session_id"] == ready["session_id"]
          av_ws.send_json({
            "type": "answer",
            "session_id": ready["session_id"],
            "sdp": "v=0 answer",
            "mid": "0",
          })
          answer = admin_ws.receive_json()
          assert answer["type"] == "answer"
          assert answer["endpoint"] == "av"
          assert answer["sdp"] == "v=0 answer"
          # ICE restart falls back to a browser-side full rebuild, reported
          # explicitly by the device; a busy viewer gets bye with a reason.
          av_ws.send_json({
            "type": "ice_restart_result",
            "session_id": ready["session_id"],
            "ok": False,
            "reason": "ice_restart_not_supported",
            "fallback": "full_rebuild",
          })
          restart = admin_ws.receive_json()
          assert restart["type"] == "ice_restart_result"
          assert restart["ok"] is False
          assert restart["reason"] == "ice_restart_not_supported"
          assert restart["fallback"] == "full_rebuild"
          av_ws.send_json({
            "type": "bye",
            "session_id": ready["session_id"],
            "reason": "busy",
            "max_viewers": 4,
          })
          busy = admin_ws.receive_json()
          assert busy["type"] == "bye"
          assert busy["reason"] == "busy"
          assert busy["max_viewers"] == 4
          # Only the device may originate an ice_restart_result.
          admin_ws.send_json({
            "type": "ice_restart_result",
            "endpoint": "av",
            "reason": "spoofed",
          })
          spoof = recv_type(admin_ws, "error")
          assert spoof["error"] == "invalid_message"
          # candidate and bye relay
          admin_ws.send_json({"type": "candidate", "endpoint": "data", "candidate": {"candidate": "c"}})
          cand = data_ws.receive_json()
          assert cand["type"] == "candidate"
          assert cand["candidate"] == {"candidate": "c"}
          # offline after 15s without heartbeat
          clock.now += 16
          deadline = clock.now + 5
          status = None
          while clock.now < deadline:
            clock.now += 1
            message = admin_ws.receive_json()
            if message.get("type") == "endpoint_status":
              status = message
              break
          assert status is not None
          assert all(not e["online"] for e in status["endpoints"])
          admin_ws.send_json({"type": "offer", "endpoint": "av", "sdp": "v=0 again"})
          err = recv_type(admin_ws, "error")
          assert err["error"] in {"endpoint_offline", "invalid_message"}
          # data ping keeps it alive on next status broadcast
          data_ws.send_json({"type": "ping", "ts": 1})
          pong = None
          for _ in range(5):
            message = data_ws.receive_json()
            if message.get("type") == "pong":
              pong = message
              break
          assert pong is not None and pong["ts"] == 1


def test_bad_device_signature_rejected(tmp_path: Path) -> None:
  client, clock, settings = make_client(tmp_path)
  with client:
    with client.websocket_connect("/ws") as ws:
      ws.send_json({"type": "hello"})
      hello = ws.receive_json()
      ws.send_json({
        "type": "auth",
        "client": "device",
        "device_id": "dev-av",
        "endpoint": "av",
        "challenge": hello["challenge"],
        "signature": "00" * 32,
      })
      err = ws.receive_json()
      assert err["error"] == "unauthorized"


def test_max_four_browsers_and_fifth_busy(tmp_path: Path) -> None:
  client, clock, settings = make_client(tmp_path, max_viewers=4)
  with client:
    with client.websocket_connect("/ws") as admin_ws:
      admin_token = ws_auth(admin_ws, code=admin_code_from_file(tmp_path))["token"]
      codes = [
        client.post(
          "/api/admin/pairing-codes",
          params={"token": admin_token},
          json={"role": "viewer"},
        ).json()["code"]
        for _ in range(4)
      ]
      sockets = []
      for code in codes:
        cm = client.websocket_connect("/ws")
        ws = cm.__enter__()
        sockets.append((cm, ws))
        ready = ws_auth(ws, code=code)
        assert ready["type"] == "ready"
      extra_code = client.post(
        "/api/admin/pairing-codes",
        params={"token": admin_token},
        json={"role": "viewer"},
      )
      assert extra_code.status_code == 200
      fifth = extra_code.json()["code"]
      with client.websocket_connect("/ws") as ws:
        ws.send_json({"type": "hello"})
        ws.receive_json()
        ws.send_json({"type": "auth", "pairing_code": fifth})
        err = ws.receive_json()
        assert err["error"] == "busy"
      # code not consumed on busy
      cm, ws = sockets.pop()
      cm.__exit__(None, None, None)
      with client.websocket_connect("/ws") as ws:
        ready = ws_auth(ws, code=fifth)
        assert ready["type"] == "ready"
      for cm, _ws in sockets:
        cm.__exit__(None, None, None)


def test_jwt_expiry_ends_session(tmp_path: Path) -> None:
  clock = Clock()
  client, clock, settings = make_client(tmp_path, clock)
  with client:
    with client.websocket_connect("/ws") as admin_ws:
      ready = ws_auth(admin_ws, code=admin_code_from_file(tmp_path))
      code = client.post(
        "/api/admin/pairing-codes",
        params={"token": ready["token"]},
        json={"role": "viewer"},
      ).json()["code"]
      with client.websocket_connect("/ws") as viewer_ws:
        viewer_ready = ws_auth(viewer_ws, code=code)
        refresh = client.get("/api/session", params={"token": viewer_ready["token"]})
        assert refresh.status_code == 200
        clock.now += 901
        err = viewer_ws.receive_json()
        assert err["type"] == "error"
        assert err["error"] == "session_expired"
        assert client.get("/api/session", params={"token": viewer_ready["token"]}).status_code == 401


def test_heartbeat_timeout_and_refresh_before_expiry(tmp_path: Path) -> None:
  clock = Clock()
  client, clock, settings = make_client(tmp_path, clock)
  with client:
    with client.websocket_connect("/ws") as admin_ws:
      ready = ws_auth(admin_ws, code=admin_code_from_file(tmp_path))
      clock.now += 14 * 60
      admin_ws.send_json({"type": "auth", "session_token": ready["token"]})
      refreshed = admin_ws.receive_json()
      assert refreshed["type"] == "ready"
      assert refreshed["token"] != ready["token"]
      assert refreshed["token_expires_at"] - clock.now == 900
      with client.websocket_connect("/ws") as idle_ws:
        code = client.post(
          "/api/admin/pairing-codes",
          params={"token": refreshed["token"]},
          json={"role": "viewer"},
        ).json()["code"]
        idle_ready = ws_auth(idle_ws, code=code)
        # no ping for 31 seconds -> timeout on housekeeping tick
        clock.now += 31
        err = idle_ws.receive_json()
        assert err["type"] == "error"
        assert err["error"] == "timeout"
        assert idle_ready["session_id"]


def test_static_web_same_origin_served(tmp_path: Path) -> None:
  web_dir = tmp_path / "web"
  web_dir.mkdir()
  (web_dir / "index.html").write_text("<!doctype html><title>robot console</title>", encoding="utf-8")
  client, clock, settings = make_client(tmp_path, web_root=str(web_dir))
  with client:
    response = client.get("/")
    assert response.status_code == 200
    assert "robot console" in response.text
    assert client.get("/healthz").json()["status"] == "ok"


def test_invalid_relay_message_rejected(tmp_path: Path) -> None:
  client, clock, settings = make_client(tmp_path)
  with client:
    with client.websocket_connect("/ws") as admin_ws:
      ready = ws_auth(admin_ws, code=admin_code_from_file(tmp_path))
      assert ready["type"] == "ready"
      admin_ws.send_json({"type": "offer", "endpoint": "nope", "sdp": "v=0"})
      err = admin_ws.receive_json()
      assert err["error"] == "invalid_message"
      admin_ws.send_json({"type": "offer", "endpoint": "av"})
      err = admin_ws.receive_json()
      assert err["error"] == "invalid_message"


def test_payload_byte_limit(tmp_path: Path) -> None:
  client, clock, settings = make_client(tmp_path)
  with client:
    with client.websocket_connect("/ws") as admin_ws:
      ready = ws_auth(admin_ws, code=admin_code_from_file(tmp_path))
      assert ready["type"] == "ready"
      admin_ws.send_text("x" * (settings.max_message_bytes + 1))
      err = admin_ws.receive_json()
      assert err["type"] == "error"
      assert err["error"] == "invalid_message"


def test_silent_peer_times_out_even_when_other_frames_arrive(tmp_path: Path) -> None:
  clock = Clock()
  client, clock, settings = make_client(tmp_path, clock)
  with client:
    with client.websocket_connect("/ws") as admin_ws:
      ready = ws_auth(admin_ws, code=admin_code_from_file(tmp_path))
      assert client.get("/api/status").status_code == 401
      assert client.get("/api/status", params={"token": ready["token"]}).status_code == 200
      code = client.post(
        "/api/admin/pairing-codes",
        params={"token": ready["token"]},
        json={"role": "viewer"},
      ).json()["code"]
      with client.websocket_connect("/ws") as viewer_ws:
        ws_auth(viewer_ws, code=code)
        # The viewer keeps sending non-pong traffic, but never answers ping.
        clock.now += 31
        viewer_ws.send_json({"type": "ping", "ts": 1})
        assert recv_type(viewer_ws, "pong")["ts"] == 1
        err = recv_type(viewer_ws, "error")
        assert err["error"] == "timeout"


def test_hub_tick_dispatches_heartbeat_pings(tmp_path: Path) -> None:
  import asyncio

  clock = Clock()
  settings = make_settings(tmp_path)
  hub = Hub(settings, clock)

  class FakeWs:
    def __init__(self) -> None:
      self.sent: list[dict] = []

    async def send_json(self, payload: dict) -> None:
      self.sent.append(payload)

    async def close(self, code: int = 1000) -> None:
      pass

  ws = FakeWs()
  hub.authenticate_browser(ws, clock.now, pairing_code=hub.ensure_admin_code(clock.now).code)
  clock.now += 11
  asyncio.run(hub.tick(clock.now))
  assert any(msg["type"] == "ping" for msg in ws.sent)


def test_default_origins_are_https_localhost_or_dev_ports() -> None:
  assert "https://localhost:8443" in DEFAULT_ALLOWED_ORIGINS
  assert all("localhost" in origin or "127.0.0.1" in origin for origin in DEFAULT_ALLOWED_ORIGINS)
