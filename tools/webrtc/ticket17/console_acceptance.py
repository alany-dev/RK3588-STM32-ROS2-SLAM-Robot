#!/usr/bin/env python3
# Ticket 17 browser acceptance over the Chromium DevTools Protocol.
# Drives the real console page on the board with the Data node's telemetry /
# telemetry-map stream from fake ROS topics, then feeds synthetic av-perception
# schema-v1 fixtures through the debug hook to verify the matched-capture and
# gated-live overlays (TTL, 2/8 px, masks, depth).  It also verifies map
# version replacement, reconnect snapshots, role revocation and the absence of
# browser console errors.
import argparse
import asyncio
import base64
import json
import re
import sys
import time
import urllib.request
from datetime import datetime, timezone

import websockets


def utc_now():
    return datetime.now(timezone.utc).isoformat().replace('+00:00', 'Z')


class Cdp:
    def __init__(self, ws_url):
        self.ws_url = ws_url
        self.ws = None
        self.next_id = 1
        self.pending = {}
        self.sessions = {}

    async def connect(self):
        self.ws = await websockets.connect(self.ws_url, max_size=None)
        self.reader = asyncio.create_task(self._reader())

    async def _reader(self):
        try:
            async for raw in self.ws:
                message = json.loads(raw)
                if 'id' in message:
                    future = self.pending.pop(message['id'], None)
                    if future is None or future.done():
                        continue
                    if 'error' in message:
                        future.set_exception(RuntimeError(f"CDP error: {message['error']}"))
                    else:
                        future.set_result(message.get('result', {}))
                    continue
                ctx = self.sessions.get(message.get('sessionId'))
                if ctx is None:
                    continue
                method = message.get('method')
                params = message.get('params', {})
                if method == 'Runtime.exceptionThrown':
                    details = params.get('exceptionDetails', {})
                    ctx['errors'].append({
                        'kind': 'exception',
                        'text': details.get('text', '') + ' ' +
                            (details.get('exception') or {}).get('description', ''),
                    })
                elif method == 'Runtime.consoleAPICalled' and params.get('type') in ('error', 'assert'):
                    text = ' '.join(str(arg.get('value', arg.get('description', '')))
                                    for arg in params.get('args', []))
                    ctx['errors'].append({'kind': 'console.' + params['type'], 'text': text})
                elif method == 'Log.entryAdded' and params.get('entry', {}).get('level') == 'error':
                    ctx['errors'].append({'kind': 'log.error', 'text': params['entry'].get('text', '')})
        except Exception as error:
            for future in self.pending.values():
                if not future.done():
                    future.set_exception(RuntimeError(f'CDP reader stopped: {error}'))

    async def send(self, method, params=None, session_id=None, timeout=20):
        message_id = self.next_id
        self.next_id += 1
        future = asyncio.get_running_loop().create_future()
        self.pending[message_id] = future
        payload = {'id': message_id, 'method': method, 'params': params or {}}
        if session_id:
            payload['sessionId'] = session_id
        await self.ws.send(json.dumps(payload))
        try:
            return await asyncio.wait_for(future, timeout)
        except asyncio.TimeoutError:
            self.pending.pop(message_id, None)
            raise RuntimeError(f'{method}: timeout')


async def open_target(cdp, name, url):
    created = await cdp.send('Target.createTarget', {'url': 'about:blank'})
    attached = await cdp.send('Target.attachToTarget', {
        'targetId': created['targetId'], 'flatten': True,
    })
    ctx = {
        'name': name, 'target_id': created['targetId'],
        'session_id': attached['sessionId'], 'errors': [],
    }
    cdp.sessions[ctx['session_id']] = ctx
    await cdp.send('Runtime.enable', {}, ctx['session_id'])
    await cdp.send('Log.enable', {}, ctx['session_id'])
    await cdp.send('Page.enable', {}, ctx['session_id'])
    await cdp.send('Page.navigate', {'url': url}, ctx['session_id'])
    return ctx


async def evaluate(cdp, ctx, expression, timeout=15):
    response = await cdp.send('Runtime.evaluate', {
        'expression': expression, 'awaitPromise': True, 'returnByValue': True,
    }, ctx['session_id'], timeout)
    if 'exceptionDetails' in response:
        details = response['exceptionDetails']
        raise RuntimeError(f"evaluate failed: {details.get('text')} {(details.get('exception') or {}).get('description', '')}")
    return response.get('result', {}).get('value')


async def wait_for(cdp, ctx, expression, timeout_s, label, interval_s=0.25):
    start = time.monotonic()
    last = None
    while time.monotonic() - start < timeout_s:
        try:
            last = await evaluate(cdp, ctx, expression)
            if last:
                return last
        except Exception as error:
            last = str(error)
        await asyncio.sleep(interval_s)
    raise RuntimeError(f'timeout waiting for {label} (last={last!r})')


async def snapshot(cdp, ctx):
    return await evaluate(cdp, ctx, 'window.__robotConsole ? window.__robotConsole.snapshot() : null')


async def click(cdp, ctx, element_id):
    return await evaluate(cdp, ctx, f"(() => {{ const n = document.getElementById({json.dumps(element_id)}); if (!n) return false; n.click(); return true; }})()")


async def bring_to_front(cdp, ctx):
    await cdp.send('Page.bringToFront', {}, ctx['session_id'])
    await wait_for(cdp, ctx, "document.visibilityState === 'visible'", 5, f"{ctx['name']} visible")
    await asyncio.sleep(0.2)


def check(condition, message, details=None):
    if not condition:
        suffix = '' if details is None else ' (' + json.dumps(details, ensure_ascii=False)[:600] + ')'
        raise RuntimeError(f'check failed: {message}{suffix}')


def varint(value):
    out = []
    while True:
        byte = value & 0x7f
        value >>= 7
        if value:
            byte |= 0x80
        out.append(byte)
        if not value:
            return out


def rle_encode(data):
    out = []
    current = 1 if data[0] else 0
    run = 0
    for value in data:
        bit = 1 if value else 0
        if bit == current:
            run += 1
        else:
            out.extend(varint(run)); out.extend(varint(current))
            current = bit; run = 1
    out.extend(varint(run)); out.extend(varint(current))
    return bytes(out)


def default_object(overrides=None):
    obj = {
        'track_id': 3, 'class_id': 0, 'class_name': 'person', 'confidence': 0.9,
        'state': 'active', 'age_ms': 500, 'time_since_update_ms': 0, 'hits': 5,
        'box2d_capture': [700, 300, 800, 600], 'mask': None, 'mask_px': 0,
        'r_class_used': 0, 'has_3d': True, 'z_depth_m': 5.0,
        'surface_method': 'mask_depth',
        'cut': {'left': False, 'right': False, 'bottom': False, 'mask_touch': False},
        'pos_cam_capture': [0, 0, 5], 'pos_map_capture': [0, 0, 10],
        'vel_world': [0, 0, 0], 'speed_mps': 0, 'speed_kmh': 0,
        'vel_state': 'valid', 'vel_samples': 10, 'vel_coverage': 1,
        'vel_age_ms': 0, 'vel_sigma_mps': 0, 'moving': False,
        'moving_threshold_mps': 1.389, 'comp_mode': 'ego',
        'pred_pos_map': [0, 0, 10], 'pred_pos_base_link': [0, 0, 10],
        'pred_pixel': [768, 432], 'pred_residual_sigma_m': 0.05,
        'pred_residual_px': 5, 'pred_budget_ok': True,
        'gate': 'warn', 'out_of_fov': False, 'occluded': False,
        'live_draw': True, 'omit_reason': '',
    }
    if overrides:
        obj.update(overrides)
    return obj


def build_perception(frame_id, capture_ts_us, objects, mask_space='image', depth=None,
                     depth_w=0, depth_h=0, k_overrides=None):
    mask_blob = bytearray()
    meta_objects = []
    mask_count = 0
    for obj in objects:
        item = dict(obj)
        mask = item.get('mask')
        if mask:
            encoded = rle_encode(mask['data'])
            offset = len(mask_blob)
            mask_blob.extend(encoded)
            mask_count += 1
            item['mask'] = {
                'space': mask.get('space', mask_space), 'x0': mask['x0'],
                'y0': mask['y0'], 'w': mask['w'], 'h': mask['h'],
                'offset': offset, 'length': len(encoded),
            }
        else:
            item['mask'] = None
        meta_objects.append(item)
    depth = depth or []
    depth_bytes = len(depth) * 2
    k = {
        'valid': True, 'fx': 1000.0, 'fy': 1000.0, 'cx': 768.0, 'cy': 432.0,
        'width': 1536.0, 'height': 864.0, 'source': 'fixture',
        'calibration_version': 'v1',
    }
    if k_overrides:
        k.update(k_overrides)
    meta = {
        'schema': 'av-perception', 'schema_version': 1, 'frame_id': frame_id,
        'capture_ts_us': capture_ts_us, 'fusion_ts_us': capture_ts_us,
        'publish_ts_us': capture_ts_us,
        'depth_valid': bool(depth), 'depth_frame_id': frame_id, 'depth_age_ms': 0,
        'comp_mode': 'ego',
        'seg': {
            'valid': True, 'input_width': 640, 'input_height': 640,
            'mode': 'letterbox', 'image_width': 1536, 'image_height': 864,
            'resized_width': 1280, 'resized_height': 720,
            'pad_left': 0, 'pad_top': 140,
        },
        'k': k,
        'eis': {
            'valid': True, 'virtual_rotation': [1, 0, 0, 0, 1, 0, 0, 0, 1],
            'source_crop': [0, 0, 1536, 864], 'calibration_version': 'v1',
        },
        'depth': {
            'valid': bool(depth), 'frame_id': frame_id, 'age_ms': 0,
            'width': depth_w, 'height': depth_h, 'unit': 'mm',
            'scale_m': 0.001, 'downsampled': False,
        },
        'plane': {
            'valid': False, 'n': [0, -1, 0], 'd0': 0,
            'camera_height_m': 0, 'inlier_ratio': 0, 'residual_m': 0,
            'inliers': 0, 'candidates': 0,
        },
        'ego': {
            'capture': {'valid': True, 'frame_id': 'map', 'position': [0, 0, 0], 'quaternion': [0, 0, 0, 1]},
            'publish': {'valid': True, 'frame_id': 'map', 'position': [0, 0, 0], 'quaternion': [0, 0, 0, 1]},
            'base_from_camera': {'valid': True, 't': [0, 0, 0], 'q': [0, 0, 0, 1]},
        },
        'comp_policy': {
            'solid_px': 2, 'warn_px': 8, 'hide_px': 8, 'pos_budget_m': 0.2,
            'ttl_ms': 300, 'tau_decay_s': 0.5, 'max_pred_age_s': 1.0,
            'velocity_window_s': 3.0,
        },
        'degraded': {
            'flag': False, 'masks_dropped': 0, 'objects_dropped': 0,
            'depth_downsampled': False,
        },
        'objects': meta_objects,
    }
    meta_bytes = json.dumps(meta, separators=(',', ':')).encode('utf-8')
    payload = 64 + len(meta_bytes) + depth_bytes + len(mask_blob)
    out = bytearray(4 + payload)
    view = memoryview(out)
    import struct
    struct.pack_into('<I', out, 0, payload)
    struct.pack_into('<I', out, 4, 0x50435052)
    struct.pack_into('<H', out, 8, 1)
    flags = (1 << 1) | (1 << 3) | (1 << 4) | (1 << 5)
    if depth:
        flags |= 1 << 0
    struct.pack_into('<H', out, 10, flags)
    struct.pack_into('<Q', out, 12, frame_id)
    struct.pack_into('<Q', out, 20, capture_ts_us)
    struct.pack_into('<Q', out, 28, capture_ts_us)
    struct.pack_into('<Q', out, 36, capture_ts_us)
    struct.pack_into('<I', out, 44, len(meta_bytes))
    struct.pack_into('<I', out, 48, depth_bytes)
    struct.pack_into('<H', out, 52, depth_w)
    struct.pack_into('<H', out, 54, depth_h)
    struct.pack_into('<H', out, 56, len(meta_objects))
    struct.pack_into('<H', out, 58, mask_count)
    struct.pack_into('<I', out, 60, len(mask_blob))
    struct.pack_into('<I', out, 64, payload)
    out[68:68 + len(meta_bytes)] = meta_bytes
    depth_start = 68 + len(meta_bytes)
    for index, value in enumerate(depth):
        struct.pack_into('<H', out, depth_start + index * 2, value)
    out[depth_start + depth_bytes:depth_start + depth_bytes + len(mask_blob)] = mask_blob
    return bytes(out)


def build_frame_meta(frame_id, capture_mono_ns, rtp=12345):
    return {
        'type': 'frame_meta', 'frame_id': frame_id,
        'capture_ts_mono_ns': capture_mono_ns, 'rtp_timestamp': rtp,
        'pose': {
            'valid': True,
            'map_from_base': {
                'valid': True, 'target_frame': 'map', 'source_frame': 'base_link',
                'translation': [0, 0, 0], 'rotation': [0, 0, 0, 1],
            },
            'base_from_camera': {
                'valid': True, 'target_frame': 'base_link', 'source_frame': 'camera',
                'translation': [0, 0, 0], 'rotation': [0, 0, 0, 1],
            },
        },
    }


async def feed_fixture(cdp, ctx, frame_meta, perception_bytes):
    payload = json.dumps({
        'frameMeta': frame_meta,
        'perception': base64.b64encode(perception_bytes).decode('ascii'),
    })
    await evaluate(cdp, ctx, "(() => { const p = " + payload + ";"
        " const bin = atob(p.perception); const bytes = new Uint8Array(bin.length);"
        " for (let i = 0; i < bin.length; i += 1) bytes[i] = bin.charCodeAt(i);"
        " window.__robotConsole.feedFrameMeta(p.frameMeta);"
        " window.__robotConsole.feedPerception(bytes); return true; })()")


async def robot_now_ms(cdp, ctx):
    return await evaluate(cdp, ctx, "(() => { const s = window.__robotConsole.snapshot();"
        " return s.av.clock.valid ? performance.now() + s.av.clock.offset_ms : 1_000_000; })()")


CANVAS_PIXELS = """(() => {
  const count = (id) => {
    const c = document.getElementById(id); if (!c || !c.width || !c.height) return { w: 0, h: 0, bright: 0, colored: 0 };
    const ctx = c.getContext('2d'); if (!ctx) return { w: c.width, h: c.height, bright: 0, colored: 0 };
    const d = ctx.getImageData(0, 0, c.width, c.height).data;
    let bright = 0; let colored = 0;
    for (let i = 0; i < d.length; i += 4) {
      const r = d[i], g = d[i + 1], b = d[i + 2], a = d[i + 3];
      if (a > 0 && r + g + b > 160) bright += 1;
      if (a > 0 && (Math.abs(r - g) > 25 || Math.abs(g - b) > 25 || Math.abs(r - b) > 25)) colored += 1;
    }
    return { w: c.width, h: c.height, bright, colored };
  };
  return { global: count('global-map'), local: count('local-map'), osd: count('video-osd') };
})()"""


async def run(options):
    result = {
        'schema': 'ticket17-console-acceptance-v1',
        'started_at': utc_now(),
        'base': options.base,
        'steps': {},
        'measurements': {},
        'console_errors': {},
    }
    version = json.loads(urllib.request.urlopen(
        options.cdp + '/json/version', timeout=10).read().decode('utf-8'))
    result['browser'] = version.get('Browser')
    cdp = Cdp(version['webSocketDebuggerUrl'])
    await cdp.connect()
    started = time.monotonic()
    def step(message):
        print(f"[{time.monotonic() - started:6.1f}s] {message}", file=sys.stderr, flush=True)
    admin = operator = None
    try:
        step('open admin tab')
        admin = await open_target(cdp, 'admin', f"{options.base}/?code={options.admin_code}&debug=1")
        await wait_for(cdp, admin, "(() => { const s = window.__robotConsole?.snapshot(); return !!(s && s.role === 'admin' && s.data && s.data.authenticated && !document.getElementById('console').hidden); })()", 25, 'admin console ready')
        await bring_to_front(cdp, admin)
        await wait_for(cdp, admin, "window.__robotConsole.snapshot().telemetry !== null", 15, 'admin telemetry')
        await wait_for(cdp, admin, "(() => { const m = window.__robotConsole.snapshot().maps; return !!(m.global && m.global.imageReady && m.local && m.local.imageReady); })()", 20, 'admin maps decoded')
        admin_snap = await snapshot(cdp, admin)
        admin_dom = await evaluate(cdp, admin, """(() => ({
          roleBadge: document.getElementById('role-badge').textContent,
          degradedBannerHidden: document.getElementById('degraded-banner').hidden,
          degradedBannerText: document.getElementById('degraded-banner').textContent,
          statusDegraded: document.getElementById('status-degraded').textContent,
          statusServices: document.getElementById('status-services').textContent,
          statusTelemetry: document.getElementById('status-telemetry').textContent,
          globalMeta: document.getElementById('global-map-meta').textContent,
          localMeta: document.getElementById('local-map-meta').textContent,
          estopBanner: document.getElementById('estop-banner').textContent,
        }))()""")
        degraded_reason = (admin_snap.get('telemetry') or {}).get('degraded_reason', '')
        result['steps']['admin_telemetry'] = {
            'dom': admin_dom,
            'telemetry_degraded_reason': degraded_reason,
            'map_versions': {
                'global': admin_snap['maps']['global']['version'],
                'local': admin_snap['maps']['local']['version'],
            },
        }
        check(admin_dom['roleBadge'].startswith('admin'), 'admin role badge')
        check(admin_dom['degradedBannerHidden'] == (not degraded_reason), 'degraded banner follows telemetry.degraded_reason', admin_dom)
        if degraded_reason:
            check(degraded_reason in admin_dom['degradedBannerText'], 'degraded banner text matches telemetry', admin_dom)
            check(admin_dom['statusDegraded'] == '降级', 'status degraded text')
        check('全局地图 v' in admin_dom['globalMeta'], 'global map metadata visible', admin_dom)
        check('局部代价地图 v' in admin_dom['localMeta'], 'local map metadata visible', admin_dom)

        step('create operator pairing code')
        await click(cdp, admin, 'create-operator-code')
        await wait_for(cdp, admin, "/operator 配对码: [A-Z0-9]{4}-[A-Z0-9]{4}/.test(window.__robotConsole.snapshot().logs.join('\\n'))", 10, 'operator code')
        admin_logs = '\n'.join((await snapshot(cdp, admin))['logs'])
        operator_code = re.search(r'operator 配对码: ([A-Z0-9]{4}-[A-Z0-9]{4})', admin_logs).group(1)

        step('open operator tab')
        operator = await open_target(cdp, 'operator', f"{options.base}/?code={operator_code}&debug=1")
        await bring_to_front(cdp, operator)
        await wait_for(cdp, operator, "(() => { const s = window.__robotConsole?.snapshot(); return !!(s && s.role === 'operator' && s.data && s.data.authenticated && s.av && s.av.controlOpen && s.av.videoTrack && s.av.audioTrack); })()", 30, 'operator console ready')
        await wait_for(cdp, operator, "window.__robotConsole.snapshot().telemetry !== null", 15, 'operator telemetry')
        await wait_for(cdp, operator, "(() => { const m = window.__robotConsole.snapshot().maps; return !!(m.global && m.global.imageReady && m.local && m.local.imageReady); })()", 20, 'operator maps decoded')
        step('verify map rendering and local version replacement')
        first_maps = (await snapshot(cdp, operator))['maps']
        await asyncio.sleep(1.6)
        second_snap = await snapshot(cdp, operator)
        second_maps = second_snap['maps']
        pixels = await evaluate(cdp, operator, CANVAS_PIXELS)
        check(pixels['global']['bright'] > 1000, 'global map canvas has bright map pixels', pixels['global'])
        check(pixels['local']['colored'] > 1000, 'local costmap canvas has colored costmap pixels', pixels['local'])
        check(second_maps['local']['version'] > first_maps['local']['version'], 'local map version replaces older snapshot', {'first': first_maps['local']['version'], 'second': second_maps['local']['version']})
        check(second_maps['stats']['stale'] == 0 and second_maps['stats']['rejected'] == 0, 'assembler drops nothing unexpectedly', second_maps['stats'])
        result['steps']['maps'] = {
            'global_version': first_maps['global']['version'],
            'local_version_initial': first_maps['local']['version'],
            'local_version_later': second_maps['local']['version'],
            'global_image_ready': second_maps['global']['imageReady'],
            'local_image_ready': second_maps['local']['imageReady'],
            'pixels': pixels,
            'stats': second_maps['stats'],
        }

        step('verify telemetry panels match telemetry')
        panel = await evaluate(cdp, operator, """(() => {
          const s = window.__robotConsole.snapshot(); const t = s.telemetry;
          const pose = t.pose || {}; const nav = t.nav || {}; const health = t.health || null;
          const vehicle = t.vehicle || {};
          return {
            poseText: document.getElementById('status-pose').textContent,
            navText: document.getElementById('status-nav').textContent,
            healthText: document.getElementById('status-health').textContent,
            servicesText: document.getElementById('status-services').textContent,
            latencyText: document.getElementById('status-latency').textContent,
            telemetryText: document.getElementById('status-telemetry').textContent,
            navStateDom: document.getElementById('nav-state').textContent,
            navGoalDom: document.getElementById('nav-goal').textContent,
            navRouteDom: document.getElementById('nav-route').textContent,
            hasHealth: Boolean(health),
            pose: pose, nav: nav, vehicle: vehicle,
            degradedReason: t.degraded_reason || '',
          };
        })()""")
        check(panel['poseText'].startswith('帧 '), 'pose panel shows frame', panel['poseText'])
        check(panel['navText'].startswith(str(panel['nav'].get('state', ''))), 'nav panel reflects telemetry.nav.state', panel)
        check(panel['navStateDom'] == (panel['nav'].get('state') or '—'), 'nav-state mirrors telemetry')
        expected_x = format(float(panel['pose'].get('x', 0)), '.2f')
        check(('x ' + expected_x) in panel['poseText'], 'pose panel matches telemetry x', panel['poseText'])
        check('control p95' in panel['latencyText'] and 'arbiter p95' in panel['latencyText'], 'latency panel shows both p95', panel['latencyText'])
        check(panel['servicesText'].startswith('av='), 'services panel shows health services', panel['servicesText'])
        check(str((second_snap.get('telemetry') or {}).get('seq')) in panel['telemetryText'] or 'seq ' in panel['telemetryText'], 'telemetry seq shown')
        result['steps']['telemetry_panels'] = {
            'pose': panel['poseText'], 'nav': panel['navText'], 'health': panel['healthText'],
            'services': panel['servicesText'], 'latency': panel['latencyText'],
        }

        step('perception matched-capture fixture overlay')
        await evaluate(cdp, operator, "window.__robotConsole.setPerceptionMode('matched')")
        now_ms = await robot_now_ms(cdp, operator)
        capture_us = int(now_ms * 1000)
        frame_meta = build_frame_meta(42, int(now_ms * 1_000_000))
        matched_obj = default_object({
            'mask': {'space': 'image', 'x0': 700, 'y0': 300, 'w': 2, 'h': 2, 'data': [1, 1, 1, 1]},
            'mask_px': 4, 'pos_map_capture': [1, 1, 0], 'pos_cam_capture': [0, 0, 5],
        })
        matched_bytes = build_perception(42, capture_us, [matched_obj], depth=[1000, 0, 2000, 3000], depth_w=2, depth_h=2)
        await feed_fixture(cdp, operator, frame_meta, matched_bytes)
        await wait_for(cdp, operator, "(() => { const o = window.__robotConsole.snapshot().perception.overlay; return !!(o && o.mode === 'matched' && o.drawable && o.matched && o.drawMasks && o.drawDepth); })()", 5, 'matched overlay drawable')
        matched_overlay = (await snapshot(cdp, operator))['perception']['overlay']
        matched_list = await evaluate(cdp, operator, "document.getElementById('perception-list').textContent")
        matched_status = await evaluate(cdp, operator, "document.getElementById('perception-status').textContent")
        check(matched_overlay['objects'][0]['drawable'] is True, 'matched object drawable', matched_overlay)
        check('#3 person' in matched_list, 'perception list shows object id/class', matched_list)
        check('模式 matched' in matched_status or 'matched' in matched_status, 'perception status shows mode', matched_status)
        pixels_on = await evaluate(cdp, operator, CANVAS_PIXELS)
        await evaluate(cdp, operator, "window.__robotConsole.setPerceptionMode('off')")
        await asyncio.sleep(0.35)
        pixels_off = await evaluate(cdp, operator, CANVAS_PIXELS)
        check(pixels_on['osd']['bright'] > pixels_off['osd']['bright'], 'matched overlay draws onto the video OSD canvas', {'on': pixels_on['osd'], 'off': pixels_off['osd']})
        result['steps']['matched_overlay'] = {
            'overlay': matched_overlay, 'list_has_object': '#3 person' in matched_list,
            'status': matched_status, 'osd_pixels_on': pixels_on['osd'],
            'osd_pixels_off': pixels_off['osd'],
        }

        step('TTL expiry')
        await evaluate(cdp, operator, "window.__robotConsole.setPerceptionMode('matched')")
        await asyncio.sleep(0.45)
        await wait_for(cdp, operator, "(() => { const o = window.__robotConsole.snapshot().perception.overlay; return !!(o && o.expired && !o.drawable); })()", 3, 'perception TTL expiry')
        expired_overlay = (await snapshot(cdp, operator))['perception']['overlay']
        result['steps']['ttl'] = {'expired': expired_overlay['expired'], 'reason': expired_overlay['reason'], 'age_ms': expired_overlay['ageMs']}
        check(expired_overlay['reason'] == 'expired', 'TTL reason is expired', expired_overlay)

        step('live overlay 2px/8px gate')
        await evaluate(cdp, operator, "window.__robotConsole.setPerceptionMode('live')")
        now2 = await robot_now_ms(cdp, operator)
        frame2 = build_frame_meta(42, int(now2 * 1_000_000))
        warn_obj = default_object({
            'pos_map_capture': [0, 0, 10], 'pos_cam_capture': [0, 0, 10],
            'pred_residual_px': 5, 'pred_residual_sigma_m': 0.05,
            'predict_valid_until_ts_us': int(now2 * 1000) + 1_000_000,
        })
        warn_bytes = build_perception(42, int(now2 * 1000), [warn_obj])
        await feed_fixture(cdp, operator, frame2, warn_bytes)
        await wait_for(cdp, operator, "(() => { const o = window.__robotConsole.snapshot().perception.overlay; return !!(o && o.mode === 'live' && o.objects[0] && o.objects[0].drawable && o.objects[0].gate === 'warn'); })()", 5, 'live warn gate')
        warn_overlay = (await snapshot(cdp, operator))['perception']['overlay']
        await asyncio.sleep(0.05)
        now3 = await robot_now_ms(cdp, operator)
        frame3 = build_frame_meta(42, int(now3 * 1_000_000))
        hide_obj = default_object({
            'pos_map_capture': [0, 0, 5], 'pos_cam_capture': [0, 0, 5],
            'pred_residual_px': 10, 'pred_residual_sigma_m': 0.05,
            'predict_valid_until_ts_us': int(now3 * 1000) + 1_000_000,
        })
        hide_bytes = build_perception(42, int(now3 * 1000), [hide_obj])
        await feed_fixture(cdp, operator, frame3, hide_bytes)
        await wait_for(cdp, operator, "(() => { const o = window.__robotConsole.snapshot().perception.overlay; return !!(o && o.mode === 'live' && o.objects[0] && !o.objects[0].drawable && o.objects[0].reason === 'residual'); })()", 5, 'live hide gate')
        hide_overlay = (await snapshot(cdp, operator))['perception']['overlay']
        result['steps']['live_gate'] = {
            'warn': {'gate': warn_overlay['objects'][0]['gate'], 'residual_px': warn_overlay['objects'][0]['residualPx']},
            'hide': {'reason': hide_overlay['objects'][0]['reason'], 'residual_px': hide_overlay['objects'][0]['residualPx']},
        }
        check(abs(float(warn_overlay['objects'][0]['residualPx']) - 5.0) < 0.5, 'warn residual is 5 px at z=10m', warn_overlay['objects'][0])
        check(abs(float(hide_overlay['objects'][0]['residualPx']) - 10.0) < 0.5, 'hide residual is 10 px at z=5m', hide_overlay['objects'][0])
        await evaluate(cdp, operator, "window.__robotConsole.setPerceptionMode('matched')")

        step('reconnect snapshot')
        before_reconnect = await snapshot(cdp, operator)
        complete_before = before_reconnect['maps']['stats']['complete']
        await evaluate(cdp, operator, "window.__robotConsole.rebuildData()")
        await wait_for(cdp, operator, f"""(() => {{ const s = window.__robotConsole.snapshot(); const m = s.maps; return !!(s.data.pcState === 'connected' && s.data.authenticated && s.telemetry && m.global && m.global.imageReady && m.local && m.local.imageReady && m.stats.complete > {complete_before}); }})()""", 25, 'reconnect snapshot')
        after_reconnect = await snapshot(cdp, operator)
        pixels_after = await evaluate(cdp, operator, CANVAS_PIXELS)
        check(pixels_after['global']['bright'] > 1000 and pixels_after['local']['colored'] > 1000, 'maps re-rendered after reconnect', pixels_after)
        result['steps']['reconnect'] = {
            'complete_before': complete_before,
            'complete_after': after_reconnect['maps']['stats']['complete'],
            'global_version': after_reconnect['maps']['global']['version'],
            'local_version': after_reconnect['maps']['local']['version'],
            'telemetry_seq': after_reconnect['telemetry']['seq'],
            'pixels': pixels_after,
        }

        step('admin changes operator role to viewer')
        await bring_to_front(cdp, admin)
        await evaluate(cdp, admin, "document.getElementById('admin-refresh').click(); true")
        operator_short = (await snapshot(cdp, operator))['sessionId'][:8]
        await wait_for(cdp, admin, f"document.getElementById('admin-sessions').textContent.includes({json.dumps(operator_short)})", 10, 'operator row in admin sessions')
        changed = await evaluate(cdp, admin, f"""(() => {{
          const target = {json.dumps(operator_short)};
          for (const row of document.querySelectorAll('#admin-sessions .admin-row')) {{
            if (!row.textContent.includes(target)) continue;
            const select = row.querySelector('select');
            const apply = [...row.querySelectorAll('button')].find((b) => b.textContent === '改角色');
            if (!select || !apply) continue;
            select.value = 'viewer'; apply.click(); return true;
          }}
          return false;
        }})()""")
        check(changed is True, 'role change button clicked')
        await wait_for(cdp, operator, "window.__robotConsole.snapshot().role === 'viewer'", 8, 'operator role becomes viewer')
        await bring_to_front(cdp, operator)
        viewer_ui = await evaluate(cdp, operator, """(() => {
          const s = window.__robotConsole.snapshot();
          const controlHost = document.getElementById('takeover-btn').closest('[data-roles]');
          return {
            role: s.role,
            roleBadge: document.getElementById('role-badge').textContent,
            controlHidden: controlHost ? controlHost.hidden : null,
            viewerNoteHidden: document.getElementById('viewer-readonly-note').hidden,
            motionReason: document.getElementById('motion-reason').textContent,
            adminPanelHidden: document.getElementById('admin-panel').hidden,
            audioUplinkHidden: document.getElementById('audio-uplink').hidden,
          };
        })()""")
        check(viewer_ui['controlHidden'] is True, 'control buttons removed for viewer role', viewer_ui)
        check(viewer_ui['viewerNoteHidden'] is False, 'viewer read-only note shown', viewer_ui)
        check(viewer_ui['roleBadge'].startswith('viewer'), 'role badge switches immediately', viewer_ui)
        check('只读' in viewer_ui['motionReason'], 'read-only reason shown', viewer_ui)
        rejected = await evaluate(cdp, operator, "window.__robotConsole.rawRequest('estop_request', { reason: 'role_revoked_test' }).then((r) => ({ accepted: r.accepted, reason: r.reason, type: r.type }))", 15)
        check(rejected['accepted'] is False and rejected['reason'] == 'forbidden', 'Data node rejects revoked viewer request', rejected)
        after_rejected = await snapshot(cdp, operator)
        check(after_rejected['control']['estop_latched'] is False, 'rejected E-stop did not latch', after_rejected['control'])
        result['steps']['role_revocation'] = {
            'ui': viewer_ui, 'server_reply': rejected,
            'estop_latched': after_rejected['control']['estop_latched'],
        }

        step('admin kicks operator session')
        await bring_to_front(cdp, admin)
        await evaluate(cdp, admin, "document.getElementById('admin-refresh').click(); true")
        await wait_for(cdp, admin, f"document.getElementById('admin-sessions').textContent.includes({json.dumps(operator_short)})", 10, 'operator row before kick')
        kicked = await evaluate(cdp, admin, f"""(() => {{
          const target = {json.dumps(operator_short)};
          for (const row of document.querySelectorAll('#admin-sessions .admin-row')) {{
            if (!row.textContent.includes(target)) continue;
            const kick = [...row.querySelectorAll('button')].find((b) => b.textContent === '踢出');
            if (kick && !kick.disabled) {{ kick.click(); return true; }}
          }}
          return false;
        }})()""")
        check(kicked is True, 'kick button clicked')
        await wait_for(cdp, operator, "document.getElementById('login').hidden === false && document.getElementById('console').hidden === true", 8, 'operator kicked to login')
        login_status = await evaluate(cdp, operator, "document.getElementById('login-status').textContent")
        result['steps']['session_kick'] = {'login_status': login_status}
        check('kicked' in login_status or '权限' in login_status, 'kick reason shown', login_status)

        for ctx in (admin, operator):
            result['console_errors'][ctx['name']] = ctx['errors']
        total_errors = sum(len(v) for v in result['console_errors'].values())
        result['console_errors_total'] = total_errors
        check(total_errors == 0, 'no browser console errors', result['console_errors'])
        result['ok'] = True
        result['finished_at'] = utc_now()
    except Exception as error:
        result['ok'] = False
        result['error'] = str(error)
        result['finished_at'] = utc_now()
        for ctx in (admin, operator):
            if ctx is None:
                continue
            result['console_errors'][ctx['name']] = ctx['errors']
            try:
                result[f"debug_{ctx['name']}_snapshot"] = await snapshot(cdp, ctx)
            except Exception:
                pass
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cdp', default='http://127.0.0.1:9222')
    parser.add_argument('--base', default='https://192.168.188.5:18443')
    parser.add_argument('--admin_code', required=True)
    parser.add_argument('--out', default='/tmp/t17-console-acceptance.json')
    options = parser.parse_args()
    result = asyncio.run(run(options))
    with open(options.out, 'w', encoding='utf-8') as handle:
        json.dump(result, handle, ensure_ascii=False, indent=2)
    print(json.dumps({
        'ok': result.get('ok'),
        'error': result.get('error'),
        'out': options.out,
        'console_errors_total': result.get('console_errors_total'),
        'steps': list(result.get('steps', {}).keys()),
    }, ensure_ascii=False))
    return 0 if result.get('ok') else 1


if __name__ == '__main__':
    sys.exit(main())
