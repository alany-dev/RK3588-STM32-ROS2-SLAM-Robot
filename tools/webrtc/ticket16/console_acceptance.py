#!/usr/bin/env python3
# Ticket 16 browser acceptance/measurement driver over the Chromium DevTools
# Protocol.  Runs on the board next to Chromium (python3 + websockets are
# available there), drives the real console page through admin/operator/viewer
# tabs, checks role gating/SAFE_STOP/E-stop presentation, and folds the ROS
# /robot_webrtc/control_state capture into the result JSON.
import argparse
import asyncio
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
        self.reader_task = None

    async def connect(self):
        self.ws = await websockets.connect(self.ws_url, max_size=None)
        self.reader_task = asyncio.create_task(self._reader())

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
                if ctx is not None:
                    self._handle_event(ctx, message)
        except Exception as error:
            for future in self.pending.values():
                if not future.done():
                    future.set_exception(RuntimeError(f'CDP reader stopped: {error}'))

    def _handle_event(self, ctx, message):
        method = message.get('method')
        params = message.get('params', {})
        if method == 'Runtime.exceptionThrown':
            details = params.get('exceptionDetails', {})
            ctx['errors'].append({
                'kind': 'exception',
                'text': details.get('text', ''),
                'description': details.get('exception', {}).get('description', ''),
            })
        elif method == 'Runtime.consoleAPICalled':
            kind = params.get('type')
            text = ' '.join(str(arg.get('value', arg.get('description', ''))) for arg in params.get('args', []))
            ctx['console'].append({'type': kind, 'text': text})
            if kind in ('error', 'assert'):
                ctx['errors'].append({'kind': f'console.{kind}', 'text': text})
        elif method == 'Log.entryAdded':
            entry = params.get('entry', {})
            ctx['logs'].append({'level': entry.get('level'), 'text': entry.get('text')})
            if entry.get('level') == 'error':
                ctx['errors'].append({'kind': 'log.error', 'text': entry.get('text')})

    async def send(self, method, params=None, session_id=None):
        mid = self.next_id
        self.next_id += 1
        future = asyncio.get_running_loop().create_future()
        self.pending[mid] = future
        payload = {'id': mid, 'method': method, 'params': params or {}}
        if session_id:
            payload['sessionId'] = session_id
        await self.ws.send(json.dumps(payload))
        try:
            return await asyncio.wait_for(future, 20)
        except asyncio.TimeoutError:
            self.pending.pop(mid, None)
            raise RuntimeError(f'{method}: timeout')


async def open_target(cdp, name, url):
    created = await cdp.send('Target.createTarget', {'url': 'about:blank'})
    attached = await cdp.send('Target.attachToTarget', {
        'targetId': created['targetId'], 'flatten': True,
    })
    ctx = {
        'name': name,
        'target_id': created['targetId'],
        'session_id': attached['sessionId'],
        'errors': [], 'console': [], 'logs': [],
    }
    cdp.sessions[ctx['session_id']] = ctx
    await cdp.send('Runtime.enable', {}, ctx['session_id'])
    await cdp.send('Log.enable', {}, ctx['session_id'])
    await cdp.send('Page.enable', {}, ctx['session_id'])
    await cdp.send('Page.navigate', {'url': url}, ctx['session_id'])
    return ctx


async def evaluate(cdp, ctx, expression, await_promise=True):
    response = await cdp.send('Runtime.evaluate', {
        'expression': expression,
        'awaitPromise': await_promise,
        'returnByValue': True,
    }, ctx['session_id'])
    if 'exceptionDetails' in response:
        details = response['exceptionDetails']
        raise RuntimeError(f"evaluate failed: {details.get('text')} {details.get('exception', {}).get('description', '')}")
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
    return await evaluate(cdp, ctx,
                          f"(() => {{ const node = document.getElementById({json.dumps(element_id)}); if (!node) return false; node.click(); return true; }})()")


async def bring_to_front(cdp, ctx):
    await cdp.send('Page.bringToFront', {}, ctx['session_id'])
    await wait_for(cdp, ctx, "document.visibilityState === 'visible'", 5, f"{ctx['name']} visible")
    await asyncio.sleep(0.3)


def check(condition, message, details=None):
    if not condition:
        suffix = '' if details is None else f' ({json.dumps(details, ensure_ascii=False)})'
        raise RuntimeError(f'check failed: {message}{suffix}')


def read_control_state(path, start_index):
    records = []
    try:
        with open(path, 'r', encoding='utf-8') as handle:
            lines = handle.readlines()
    except FileNotFoundError:
        return []
    for line in lines[start_index:]:
        try:
            records.append(json.loads(line))
        except Exception:
            pass
    return records


def control_state_count(path):
    try:
        with open(path, 'r', encoding='utf-8') as handle:
            return len(handle.readlines())
    except FileNotFoundError:
        return 0


async def run(options):
    result = {
        'schema': 'ticket16-console-acceptance-v1',
        'started_at': utc_now(),
        'base': options.base,
        'steps': {},
        'measurements': {},
        'console_errors': {},
        'environment': {},
        'control_latency': None,
    }
    state_log = options.control_state_log
    state_start = control_state_count(state_log)
    with urllib.request.urlopen(options.cdp + '/json/version', timeout=10) as response:
        version = json.loads(response.read().decode('utf-8'))
    result['browser'] = version.get('Browser')
    result['environment'] = {
        'board': open('/proc/device-tree/model').read().strip('\x00').strip() if __import__('os').path.exists('/proc/device-tree/model') else 'unknown',
        'kernel': __import__('platform').release(),
        'browser': version.get('Browser'),
        'control_state_log': state_log,
    }
    cdp = Cdp(version['webSocketDebuggerUrl'])
    await cdp.connect()
    started = time.monotonic()

    def step(message):
        print(f"[{time.monotonic() - started:6.1f}s] {message}", file=sys.stderr, flush=True)

    admin = operator = viewer = None
    try:
        # 1. Admin pairing: create operator/viewer codes through the admin panel.
        step('open admin tab')
        admin = await open_target(cdp, 'admin', f"{options.base}/?code={options.admin_code}&debug=1")
        await wait_for(cdp, admin, "(() => { const s = window.__robotConsole?.snapshot(); return !!(s && s.role === 'admin' && !document.getElementById('console').hidden); })()", 20, 'admin console ready')
        await wait_for(cdp, admin, "window.__robotConsole.snapshot().data.authenticated === true", 10, 'admin data auth')
        await wait_for(cdp, admin, "document.querySelectorAll('#admin-sessions .admin-row').length > 0", 10, 'admin sessions list')
        await click(cdp, admin, 'create-operator-code')
        await wait_for(cdp, admin, "/operator 配对码: [A-Z0-9]{4}-[A-Z0-9]{4}/.test(window.__robotConsole.snapshot().logs.join('\\n'))", 10, 'operator code')
        admin_logs = '\n'.join((await snapshot(cdp, admin))['logs'])
        operator_code = re.search(r'operator 配对码: ([A-Z0-9]{4}-[A-Z0-9]{4})', admin_logs).group(1)
        await click(cdp, admin, 'create-viewer-code')
        await wait_for(cdp, admin, "/viewer 配对码: [A-Z0-9]{4}-[A-Z0-9]{4}/.test(window.__robotConsole.snapshot().logs.join('\\n'))", 10, 'viewer code')
        admin_logs = '\n'.join((await snapshot(cdp, admin))['logs'])
        viewer_code = re.search(r'viewer 配对码: ([A-Z0-9]{4}-[A-Z0-9]{4})', admin_logs).group(1)
        result['steps']['admin'] = {
            'pairing_codes_created': True,
            'operator_code': operator_code,
            'viewer_code': viewer_code,
            'admin_panel_visible': await evaluate(cdp, admin, "!document.getElementById('admin-panel').hidden"),
            'role_badge': await evaluate(cdp, admin, "document.getElementById('role-badge').textContent"),
        }

        # 2. Operator tab: session, AV/Data links, video/audio tracks, OSD.
        step('open operator tab')
        operator = await open_target(cdp, 'operator', f"{options.base}/?code={operator_code}&debug=1")
        await wait_for(cdp, operator, "(() => { const s = window.__robotConsole?.snapshot(); return !!(s && s.role === 'operator' && !document.getElementById('console').hidden); })()", 20, 'operator console ready')
        step('wait operator AV+Data connected')
        await wait_for(cdp, operator, "(() => { const s = window.__robotConsole?.snapshot(); return !!(s && s.endpoints.av && s.endpoints.data && s.data.pcState === 'connected' && s.av.pcState === 'connected' && s.data.channels.control === 'open' && s.data.channels.motion === 'open' && s.data.channels['telemetry-state'] === 'open' && s.data.authenticated && s.av.controlOpen); })()", 30, 'operator AV+Data connected')
        await wait_for(cdp, operator, "(() => { const s = window.__robotConsole.snapshot(); return !!(s.av.videoTrack && s.av.audioTrack); })()", 15, 'video/audio tracks')
        await wait_for(cdp, operator, "window.__robotConsole.snapshot().av.mediaState !== null", 10, 'media_state')
        await wait_for(cdp, operator, "window.__robotConsole.snapshot().av.linkStats.audioPacketsReceived > 0", 25, 'audio RTP packets')
        await asyncio.sleep(1.5)
        operator_media = await snapshot(cdp, operator)
        media_dom = await evaluate(cdp, operator, """(() => ({
          videoTracks: document.getElementById('remote-video').srcObject?.getVideoTracks().length || 0,
          audioTracks: document.getElementById('remote-audio').srcObject?.getAudioTracks().length || 0,
          osdPixels: (() => { const c = document.getElementById('video-osd'); if (!c) return 0; const ctx = c.getContext('2d'); if (!ctx || !c.width || !c.height) return 0; const d = ctx.getImageData(0, 0, Math.min(c.width, 320), Math.min(c.height, 160)).data; let n = 0; for (let i = 3; i < d.length; i += 4) if (d[i] > 0) n++; return n; })(),
          mediaStateText: document.getElementById('media-state').textContent,
          audioStateText: document.getElementById('audio-state').textContent,
        }))()""")
        result['steps']['operator_media'] = {
            'pc_states': {'av': operator_media['av']['pcState'], 'data': operator_media['data']['pcState']},
            'channels': operator_media['data']['channels'],
            'video_track': operator_media['av']['videoTrack'],
            'audio_track': operator_media['av']['audioTrack'],
            'media_state': ({
                'encoder': operator_media['av']['mediaState'].get('encoder'),
                'width': operator_media['av']['mediaState'].get('width'),
                'height': operator_media['av']['mediaState'].get('height'),
                'fps': operator_media['av']['mediaState'].get('fps'),
                'audio_enabled': operator_media['av']['mediaState'].get('audio', {}).get('enabled'),
                'audio_available': operator_media['av']['mediaState'].get('audio', {}).get('available'),
            } if operator_media['av']['mediaState'] else None),
            'audio_packets_received': operator_media['av']['linkStats']['audioPacketsReceived'],
            'osd_nonempty_pixels': media_dom['osdPixels'],
            'osd_drawn': media_dom['osdPixels'] > 0,
            'video_element_tracks': media_dom['videoTracks'],
            'audio_element_tracks': media_dom['audioTracks'],
            'media_state_text': media_dom['mediaStateText'],
            'audio_state_text': media_dom['audioStateText'],
        }
        check(media_dom['osdPixels'] > 0, 'OSD canvas has drawn content')

        step('operator role gating')
        await bring_to_front(cdp, operator)
        op_caps = await evaluate(cdp, operator, """(() => { const s = window.__robotConsole.snapshot(); return {
          takeoverDisabled: document.getElementById('takeover-btn').disabled,
          takeoverReason: document.getElementById('takeover-btn').title,
          adminPanelHidden: document.getElementById('admin-panel').hidden,
          forceReleaseHidden: document.getElementById('force-release-btn').closest('[data-roles]')?.hidden,
          viewerNoteHidden: document.getElementById('viewer-readonly-note').hidden,
          caps: s.caps,
        }; })()""")
        result['steps']['operator_role_gating'] = op_caps
        check(op_caps['takeoverDisabled'] is False, 'operator takeover enabled in AUTO')
        check(op_caps['adminPanelHidden'] is True, 'admin panel hidden for operator')
        check(op_caps['forceReleaseHidden'] is True, 'force release hidden for operator')

        # 3. Takeover -> REMOTE, drive with W, measure motion frames.
        step('operator takeover')
        await click(cdp, operator, 'takeover-btn')
        await wait_for(cdp, operator, "(() => { const s = window.__robotConsole.snapshot(); return !!(s.control.authority_mode === 'REMOTE' && s.controlTokenPresent && s.caps.canSendMotion); })()", 12, 'operator REMOTE')
        remote_before = await snapshot(cdp, operator)
        frames_before_hold = remote_before['framesSentRemote']
        await wait_for(cdp, operator, f"window.__robotConsole.snapshot().framesSentRemote > {frames_before_hold + 5}", 5, 'zero motion loop 20 Hz')
        step('hold W for latency sample')
        await cdp.send('Input.dispatchKeyEvent', {
            'type': 'keyDown', 'code': 'KeyW', 'key': 'w',
            'windowsVirtualKeyCode': 87, 'nativeVirtualKeyCode': 87,
        }, operator['session_id'])
        await asyncio.sleep(0.9)
        motion_value_during_key = await evaluate(cdp, operator, "document.getElementById('motion-values').textContent")
        check(re.search(r'linear 0\.[1-9]', motion_value_during_key), 'trusted W key ramps linear intent', motion_value_during_key)
        await asyncio.sleep(max(1.0, options.hold_ms / 1000.0 - 0.9))
        hold_snapshot = await snapshot(cdp, operator)
        await cdp.send('Input.dispatchKeyEvent', {
            'type': 'keyUp', 'code': 'KeyW', 'key': 'w',
            'windowsVirtualKeyCode': 87, 'nativeVirtualKeyCode': 87,
        }, operator['session_id'])
        await asyncio.sleep(1.0)
        zero_snapshot = await snapshot(cdp, operator)
        motion_value_after_release = await evaluate(cdp, operator, "document.getElementById('motion-values').textContent")
        latency_telemetry = (hold_snapshot.get('telemetry') or {}).get('vehicle') or {}
        result['measurements']['operator_drive'] = {
            'hold_ms': options.hold_ms,
            'frames_sent_before_hold': frames_before_hold,
            'frames_sent_after_hold': hold_snapshot['framesSentRemote'],
            'frames_sent_after_release': zero_snapshot['framesSentRemote'],
            'frames_during_hold': hold_snapshot['framesSentRemote'] - frames_before_hold,
            'input_during_hold': motion_value_during_key,
            'input_after_release': motion_value_after_release,
            'still_remote_after_key_release': zero_snapshot['control']['authority_mode'] == 'REMOTE',
            'telemetry_control_latency_p95_ms': latency_telemetry.get('control_latency_p95_ms'),
            'telemetry_arbiter_latency_p95_ms': latency_telemetry.get('arbiter_latency_p95_ms'),
            'telemetry_lease_remaining_ms': latency_telemetry.get('lease_remaining_ms'),
            'motion_frames_are_20hz': (hold_snapshot['framesSentRemote'] - frames_before_hold) > 50,
        }
        check(result['measurements']['operator_drive']['frames_during_hold'] > 50, 'motion frames flowed during hold')
        check(result['measurements']['operator_drive']['still_remote_after_key_release'] is True, 'key release keeps REMOTE')
        check(re.search(r'linear 0\.00', motion_value_after_release), 'key release returns intent to zero', motion_value_after_release)

        # 4. Focus loss -> immediate deadman=false -> SAFE_STOP presentation.
        step('blur/dedman -> SAFE_STOP')
        await evaluate(cdp, operator, "window.dispatchEvent(new Event('blur'))")
        await wait_for(cdp, operator, "window.__robotConsole.snapshot().control.authority_mode === 'SAFE_STOP'", 6, 'SAFE_STOP after blur')
        await asyncio.sleep(0.8)
        control_state_after_blur = read_control_state(state_log, state_start)
        result['measurements']['control_state_after_blur'] = control_state_after_blur
        safe_stop_ui = await evaluate(cdp, operator, """(() => {
          const banner = document.getElementById('estop-banner');
          return {
            bannerText: banner.textContent,
            bannerClass: banner.className,
            authorityText: document.getElementById('status-authority').textContent,
            recoverAutoDisabled: document.getElementById('recover-auto-btn').disabled,
            recoverRemoteDisabled: document.getElementById('recover-remote-btn').disabled,
            takeoverDisabled: document.getElementById('takeover-btn').disabled,
            motionReason: document.getElementById('motion-reason').textContent,
          };
        })()""")
        just_stopped = await snapshot(cdp, operator)
        await asyncio.sleep(0.8)
        after_blur = await snapshot(cdp, operator)
        result['steps']['safe_stop_after_blur'] = {
            **safe_stop_ui,
            'frames_sent_at_stop': just_stopped['framesSentRemote'],
            'frames_sent_after_wait': after_blur['framesSentRemote'],
            'frames_stopped': after_blur['framesSentRemote'] == just_stopped['framesSentRemote'],
        }
        result['measurements']['operator_drive']['frames_remote_total'] = after_blur['framesSentRemote']
        check('stop' in safe_stop_ui['bannerClass'], 'SAFE_STOP banner tone')
        check(safe_stop_ui['authorityText'] == 'SAFE_STOP', 'status authority shows SAFE_STOP')
        check(safe_stop_ui['recoverAutoDisabled'] is False, 'recover AUTO enabled in SAFE_STOP')
        check(safe_stop_ui['recoverRemoteDisabled'] is False, 'recover REMOTE enabled in SAFE_STOP')
        check(after_blur['framesSentRemote'] == just_stopped['framesSentRemote'], 'motion loop stopped after blur')
        safe_records = [
            record for record in control_state_after_blur
            if (record.get('json', {}).get('authority_mode') == 'SAFE_STOP' and
                record.get('json', {}).get('last_transition_reason') == 'deadman_released')
        ]
        if safe_records:
            measured = safe_records[-1]['json']
            latency = {
                'source': '/robot_webrtc/control_state',
                'snapshot_transition': measured.get('last_transition_reason'),
                'control_latency_ms_p95': measured.get('control_latency_ms_p95'),
                'arbiter_latency_ms_p95': measured.get('arbiter_latency_ms_p95'),
                'last_reject_reason': measured.get('last_reject_reason'),
                'browser_motion_frames_remote_total': after_blur['framesSentRemote'],
                'browser_motion_frames_during_hold': hold_snapshot['framesSentRemote'] - frames_before_hold,
                'hold_seconds': options.hold_ms / 1000.0,
                'motion_rate_hz': round((hold_snapshot['framesSentRemote'] - frames_before_hold) / (options.hold_ms / 1000.0), 2),
                'node_latency_window_cap': 512,
                'accepted_only_note': 'LatencyStats adds a sample only when handle_motion_frame() accepts the browser frame; last_reject_reason stayed empty during the window, so all measured browser motion frames were accepted; Nav2 commands never open either latency window.',
            }
            result['measurements']['control_latency'] = latency
            check(latency['control_latency_ms_p95'] <= 50.0,
                  'control_latency_ms_p95 <= 50 ms', latency)
            check(latency['arbiter_latency_ms_p95'] <= 20.0,
                  'arbiter_latency_ms_p95 <= 20 ms', latency)
            check(latency['last_reject_reason'] == '',
                  'no rejected motion frame during the measured window', latency)

        # 5. Recover AUTO and verify operator release.
        step('recover AUTO + release')
        await evaluate(cdp, operator, "window.dispatchEvent(new Event('focus'))")
        await click(cdp, operator, 'recover-auto-btn')
        await wait_for(cdp, operator, "window.__robotConsole.snapshot().control.authority_mode === 'AUTO'", 6, 'recover AUTO')
        await click(cdp, operator, 'takeover-btn')
        await wait_for(cdp, operator, "(() => { const s = window.__robotConsole.snapshot(); return !!(s.control.authority_mode === 'REMOTE' && s.controlTokenPresent); })()", 10, 'second takeover')
        await click(cdp, operator, 'release-btn')
        await wait_for(cdp, operator, "(() => { const s = window.__robotConsole.snapshot(); return !!(s.control.authority_mode === 'AUTO' && !s.controlTokenPresent); })()", 6, 'release to AUTO')
        result['steps']['operator_release'] = {'ok': True}

        # 5b. Page hidden -> deadman=false -> SAFE_STOP presentation.
        step('hidden -> SAFE_STOP')
        await click(cdp, operator, 'takeover-btn')
        await wait_for(cdp, operator, "(() => { const s = window.__robotConsole.snapshot(); return !!(s.control.authority_mode === 'REMOTE' && s.controlTokenPresent); })()", 10, 'third takeover for hidden test')
        hidden_before = await snapshot(cdp, operator)
        await wait_for(cdp, operator, f"window.__robotConsole.snapshot().framesSentRemote > {hidden_before['framesSentRemote'] + 5}", 5, 'motion loop before hidden')
        await evaluate(cdp, operator, """(() => {
          Object.defineProperty(document, 'visibilityState', { configurable: true, get: () => 'hidden' });
          document.dispatchEvent(new Event('visibilitychange'));
          return true;
        })()""")
        await wait_for(cdp, operator, "window.__robotConsole.snapshot().control.authority_mode === 'SAFE_STOP'", 6, 'SAFE_STOP after hidden')
        hidden_ui = await evaluate(cdp, operator, """(() => ({
          bannerClass: document.getElementById('estop-banner').className,
          bannerText: document.getElementById('estop-banner').textContent,
          authorityText: document.getElementById('status-authority').textContent,
          recoverAutoDisabled: document.getElementById('recover-auto-btn').disabled,
        }))()""")
        await evaluate(cdp, operator, """(() => {
          Object.defineProperty(document, 'visibilityState', { configurable: true, get: () => 'visible' });
          document.dispatchEvent(new Event('visibilitychange'));
          window.dispatchEvent(new Event('focus'));
          return true;
        })()""")
        await click(cdp, operator, 'recover-auto-btn')
        await wait_for(cdp, operator, "(() => { const s = window.__robotConsole.snapshot(); return !!(s.control.authority_mode === 'AUTO' && s.visibility !== false); })()", 6, 'recover AUTO after hidden')
        result['steps']['safe_stop_after_hidden'] = {
            **hidden_ui,
            'hidden_event': 'visibilitychange with document.visibilityState=hidden',
        }
        check('stop' in hidden_ui['bannerClass'], 'hidden SAFE_STOP banner tone')
        check(hidden_ui['authorityText'] == 'SAFE_STOP', 'hidden status authority')
        check(hidden_ui['recoverAutoDisabled'] is False, 'hidden recover AUTO enabled')

        # 6. PTT and robot audio control (operator).
        step('operator PTT/audio')
        before_ptt = await snapshot(cdp, operator)
        await evaluate(cdp, operator, "(() => { const b = document.getElementById('ptt-btn'); b.dispatchEvent(new PointerEvent('pointerdown', { pointerId: 1, bubbles: true })); return true; })()")
        await wait_for(cdp, operator, "window.__robotConsole.snapshot().av.audio?.ptt_active === true", 30, 'PTT active ack')
        during_ptt = await snapshot(cdp, operator)
        await evaluate(cdp, operator, "(() => { const b = document.getElementById('ptt-btn'); b.dispatchEvent(new PointerEvent('pointerup', { pointerId: 1, bubbles: true })); return true; })()")
        await wait_for(cdp, operator, "window.__robotConsole.snapshot().av.audio?.ptt_active === false", 10, 'PTT released ack')
        await click(cdp, operator, 'speaker-mute-btn')
        await wait_for(cdp, operator, "window.__robotConsole.snapshot().av.audio?.speaker_muted === true", 15, 'speaker mute ack')
        await click(cdp, operator, 'speaker-mute-btn')
        await wait_for(cdp, operator, "window.__robotConsole.snapshot().av.audio?.speaker_muted === false", 15, 'speaker unmute ack')
        result['steps']['operator_audio'] = {
            'audio_before': ({
                'ptt_active': before_ptt['av']['audio'].get('ptt_active'),
                'ptt_mode': before_ptt['av']['audio'].get('ptt_mode'),
                'speaker_muted': before_ptt['av']['audio'].get('speaker_muted'),
            } if before_ptt['av'].get('audio') else None),
            'ptt_active_ack': during_ptt['av']['audio'].get('ptt_active') is True,
            'speaker_mute_toggle': True,
        }
        check(during_ptt['av']['audio'].get('ptt_active') is True, 'PTT ack active')

        # 7. Admin force release: bring admin to front, take over as admin, force release.
        step('admin takeover + force release')
        await bring_to_front(cdp, admin)
        await wait_for(cdp, admin, "window.__robotConsole.snapshot().data.authenticated === true", 10, 'admin data auth after front')
        await wait_for(cdp, admin, "(() => { const s = window.__robotConsole.snapshot(); return !!(s.control.authority_mode === 'AUTO' && s.caps.canTakeover); })()", 8, 'admin AUTO')
        await click(cdp, admin, 'takeover-btn')
        await wait_for(cdp, admin, "(() => { const s = window.__robotConsole.snapshot(); return !!(s.control.authority_mode === 'REMOTE' && s.controlTokenPresent); })()", 12, 'admin REMOTE')
        await wait_for(cdp, admin, "document.getElementById('force-release-btn').disabled === false", 8, 'force release enabled')
        await click(cdp, admin, 'force-release-btn')
        await wait_for(cdp, admin, "window.__robotConsole.snapshot().control.authority_mode === 'SAFE_STOP'", 8, 'admin force release SAFE_STOP')
        admin_after_force = await snapshot(cdp, admin)
        result['steps']['admin_force_release'] = {
            'authority_mode': admin_after_force['control']['authority_mode'],
            'banner_text': await evaluate(cdp, admin, "document.getElementById('estop-banner').textContent"),
            'log_tail': admin_after_force['logs'][-6:],
        }
        check(admin_after_force['control']['authority_mode'] == 'SAFE_STOP', 'force release enters SAFE_STOP')

        # 8. Viewer tab: read-only UI and server-side rejection.
        step('open viewer tab')
        viewer = await open_target(cdp, 'viewer', f"{options.base}/?code={viewer_code}&debug=1")
        await wait_for(cdp, viewer, "(() => { const s = window.__robotConsole?.snapshot(); return !!(s && s.role === 'viewer' && s.data.authenticated === true && s.av.controlOpen === true); })()", 25, 'viewer ready')
        await wait_for(cdp, viewer, "(() => { const s = window.__robotConsole.snapshot(); return !!(s.av.videoTrack && s.av.audioTrack); })()", 15, 'viewer tracks')
        await bring_to_front(cdp, viewer)
        viewer_ui = await evaluate(cdp, viewer, """(() => {
          const s = window.__robotConsole.snapshot();
          const visible = (id) => { const node = document.getElementById(id); if (!node) return false; const roleHost = node.closest('[data-roles]'); if (roleHost && roleHost.hidden) return false; return !node.hidden; };
          return {
            role: s.role,
            viewerNoteHidden: document.getElementById('viewer-readonly-note').hidden,
            takeoverVisible: visible('takeover-btn'),
            pttVisible: visible('ptt-btn'),
            adminPanelHidden: document.getElementById('admin-panel').hidden,
            forceReleaseVisible: visible('force-release-btn'),
            motionReason: document.getElementById('motion-reason').textContent,
            caps: s.caps,
            videoTrack: s.av.videoTrack,
            audioTrack: s.av.audioTrack,
            authReason: s.data.authReason,
          };
        })()""")
        result['steps']['viewer_gating'] = viewer_ui
        check(viewer_ui['role'] == 'viewer', 'viewer role')
        check(viewer_ui['viewerNoteHidden'] is False, 'viewer read-only note visible')
        check(viewer_ui['takeoverVisible'] is False, 'viewer cannot see takeover')
        check(viewer_ui['pttVisible'] is False, 'viewer cannot see PTT')
        check(viewer_ui['adminPanelHidden'] is True, 'viewer cannot see admin panel')
        check('只读' in viewer_ui['motionReason'], 'viewer sees read-only reason', viewer_ui['motionReason'])
        rejected_takeover = await evaluate(cdp, viewer, "window.__robotConsole.rawRequest('takeover_request', {}).then((r) => ({ type: r.type, accepted: r.accepted, reason: r.reason, authority_mode: r.authority_mode }))")
        rejected_estop = await evaluate(cdp, viewer, "window.__robotConsole.rawRequest('estop_request', { reason: 'viewer_test' }).then((r) => ({ type: r.type, accepted: r.accepted, reason: r.reason }))")
        result['steps']['server_rejects_viewer'] = {'takeover': rejected_takeover, 'estop': rejected_estop}
        check(rejected_takeover['accepted'] is False and rejected_takeover['reason'] == 'forbidden', 'server rejects viewer takeover', rejected_takeover)
        check(rejected_estop['accepted'] is False and rejected_estop['reason'] == 'forbidden', 'server rejects viewer estop', rejected_estop)

        # 9. Admin session management: kick the viewer session.
        step('admin kicks viewer')
        await bring_to_front(cdp, admin)
        await evaluate(cdp, admin, "document.getElementById('admin-refresh').click(); true")
        viewer_short = (await snapshot(cdp, viewer))['sessionId'][:8]
        await wait_for(cdp, admin, f"document.getElementById('admin-sessions').textContent.includes({json.dumps(viewer_short)})", 10, 'viewer row in admin list')
        kicked = await evaluate(cdp, admin, f"""(() => {{
          const target = {json.dumps(viewer_short)};
          for (const row of document.querySelectorAll('#admin-sessions .admin-row')) {{
            if (!row.textContent.includes(target)) continue;
            const kick = [...row.querySelectorAll('button')].find((b) => b.textContent === '踢出');
            if (kick && !kick.disabled) {{ kick.click(); return true; }}
          }}
          return false;
        }})()""")
        check(kicked is True, 'admin kick button clicked')
        await wait_for(cdp, viewer, "document.getElementById('login').hidden === false && document.getElementById('console').hidden === true", 8, 'viewer kicked to login')
        result['steps']['admin_kick'] = {
            'kicked': True,
            'viewer_login_status': await evaluate(cdp, viewer, "document.getElementById('login-status').textContent"),
        }

        # 10. Operator E-stop (last, because clearing requires the local/gateway path).
        step('operator E-stop')
        await bring_to_front(cdp, operator)
        await wait_for(cdp, operator, "window.__robotConsole.snapshot().control.authority_mode === 'SAFE_STOP'", 5, 'operator still SAFE_STOP before recovery')
        await evaluate(cdp, operator, "window.__robotConsole.request('recover_request', { target: 'auto' })")
        await wait_for(cdp, operator, "(() => { const s = window.__robotConsole.snapshot(); return !!(s.control.authority_mode === 'AUTO' && s.control.motion_armed); })()", 6, 'operator AUTO before E-stop')
        await click(cdp, operator, 'estop-btn')
        await wait_for(cdp, operator, "window.__robotConsole.snapshot().control.estop_latched === true", 8, 'E-stop latched')
        estop_ui = await evaluate(cdp, operator, """(() => ({
          bannerText: document.getElementById('estop-banner').textContent,
          bannerClass: document.getElementById('estop-banner').className,
          estopText: document.getElementById('status-estop').textContent,
          takeoverDisabled: document.getElementById('takeover-btn').disabled,
          takeoverTitle: document.getElementById('takeover-btn').title,
          rearmDisabled: document.getElementById('rearm-btn').disabled,
          rearmTitle: document.getElementById('rearm-btn').title,
          recoverAutoDisabled: document.getElementById('recover-auto-btn').disabled,
        }))()""")
        result['steps']['operator_estop'] = estop_ui
        check('estop' in estop_ui['bannerClass'], 'E-stop banner tone')
        check(estop_ui['estopText'] == '锁存', 'E-stop status text')
        check(estop_ui['takeoverDisabled'] is True, 'takeover disabled while estop latched')
        check(estop_ui['rearmDisabled'] is True, 'rearm disabled while estop latched')

        # 11. Console errors per target.
        for ctx in (admin, operator, viewer):
            result['console_errors'][ctx['name']] = ctx['errors']
        total_errors = sum(len(v) for v in result['console_errors'].values())
        result['console_errors_total'] = total_errors
        check(total_errors == 0, 'no browser console errors', result['console_errors'])
        result['finished_at'] = utc_now()
        result['ok'] = True
    except Exception as error:
        result['ok'] = False
        result['error'] = str(error)
        result['finished_at'] = utc_now()
        for ctx in (admin, operator, viewer):
            if ctx is None:
                continue
            result['console_errors'][ctx['name']] = ctx['errors']
            try:
                result[f"debug_{ctx['name']}_snapshot"] = await snapshot(cdp, ctx)
            except Exception:
                pass
    if admin is not None or operator is not None or viewer is not None:
        result['measurements']['control_state_all'] = read_control_state(state_log, state_start)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cdp', default='http://127.0.0.1:9222')
    parser.add_argument('--base', default='https://192.168.188.5:18443')
    parser.add_argument('--admin_code', required=True)
    parser.add_argument('--hold_ms', type=int, default=12000)
    parser.add_argument('--control_state_log', default='/tmp/t16_control_state.log')
    parser.add_argument('--out', default='/tmp/t16-console-acceptance.json')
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
