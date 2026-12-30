#!/usr/bin/env python3
"""Ticket 23 board acceptance: real AV/Data demo + Web console connection.

Starts a local signaling server (venv), real robot_webrtc_av + robot_webrtc_data
with real camera/IMU/audio/encode/perception models, a headless Chromium and
logs in through the one-time admin pairing code.  Verifies the console receives
telemetry, video/audio tracks, Data control channel and the calibration version
from the real AV node.

Run on the RK3588 board after sourcing ROS 2 Jazzy and the synced workspace.
"""
import argparse
import asyncio
import json
import os
import re
import secrets
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import urllib.request

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'common'))
from cdp_console import (  # noqa: E402
    Cdp, bring_to_front, evaluate, snapshot, utc_now, wait_for,
)

import yaml  # noqa: E402


def start_process(args, log_path, env=None, cwd=None):
    log_file = open(log_path, 'w', encoding='utf-8')
    process = subprocess.Popen(
        args, stdout=log_file, stderr=subprocess.STDOUT, env=env, cwd=cwd,
        start_new_session=True)
    return process, log_file


def stop_process(process, log_file, timeout=12):
    if process is None:
        return
    if process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait(timeout=5)
    if log_file:
        log_file.close()


JWT_RE = re.compile(r'eyJ[A-Za-z0-9_-]+\.[A-Za-z0-9_-]+\.[A-Za-z0-9_-]+')


def redact_log(text):
    text = JWT_RE.sub('<redacted-jwt>', text)
    text = re.sub(r'(token=)[^&\s"\']+', r'\1<redacted>', text)
    text = re.sub(r'(code=)[A-Za-z0-9-]+', r'\1<redacted>', text)
    text = re.sub(r'(Authorization:\s*Bearer\s+)\S+', r'\1<redacted>', text)
    return text


def wait_url(url, timeout=25.0):
    deadline = time.time() + timeout
    last = None
    while time.time() < deadline:
        try:
            with urllib.request.urlopen(url, timeout=1.5) as response:
                if response.status == 200:
                    return response.read().decode('utf-8')
        except Exception as error:  # noqa: BLE001
            last = error
        time.sleep(0.25)
    raise RuntimeError(f'url not ready: {url} ({last})')


def base_env(workspace):
    env = os.environ.copy()
    libs = ['/home/cat/.local/lib', '/home/cat/local/lib',
            os.path.join(workspace, 'audio-deps', 'usr', 'lib', 'aarch64-linux-gnu'),
            '/opt/ros/jazzy/lib']
    existing = env.get('LD_LIBRARY_PATH', '')
    env['LD_LIBRARY_PATH'] = ':'.join(libs + ([existing] if existing else []))
    return env


async def run(options):
    workspace = options.workspace
    calibration_file = os.path.expanduser(options.calibration_file)
    if not os.path.isfile(calibration_file):
        raise RuntimeError(f'calibration file not found: {calibration_file}')
    with open(calibration_file, 'r', encoding='utf-8') as handle:
        record = yaml.safe_load(handle) or {}
    expected_version = record.get('calibration_version', '')
    result = {
        'schema': 'ticket23-demo-console-acceptance-v1',
        'started_at': utc_now(),
        'workspace': workspace,
        'calibration_file': calibration_file,
        'calibration_version': expected_version,
        'steps': {},
        'checks': {},
        'console_errors': {},
    }
    errors = []

    def record_check(name, condition, detail=''):
        result['checks'][name] = {'ok': bool(condition), 'detail': detail}
        if not condition:
            errors.append(f'{name}: {detail}')
        return bool(condition)

    work = tempfile.mkdtemp(prefix='t23-demo-')
    signaling = signaling_log = launch = launch_log = browser = browser_log = None
    cdp = None
    admin = None
    try:
        port = options.port
        jwt_secret = secrets.token_hex(32)
        turn_secret = secrets.token_hex(32)
        av_secret = secrets.token_hex(24)
        data_secret = secrets.token_hex(24)
        admin_code_file = os.path.join(work, 'admin-pairing-code')
        env = base_env(workspace)
        env.update({
            'SIGNALING_ROBOT_ID': 'robot',
            'SIGNALING_JWT_SECRET': jwt_secret,
            'TURN_STATIC_AUTH_SECRET': turn_secret,
            'TURN_HOST': '127.0.0.1',
            'TURN_REALM': 'robot.local',
            'TURN_UDP_PORT': '3478',
            'TURN_TLS_PORT': '5349',
            'TURN_EXTERNAL_IP': '127.0.0.1',
            'TURN_ALLOW_SELF_SIGNED': '1',
            'SIGNALING_ALLOWED_ORIGINS':
                f'http://127.0.0.1:{port},http://localhost:{port}',
            'SIGNALING_DEVICES': json.dumps([
                {'device_id': 'robot-av', 'endpoint': 'av', 'secret': av_secret},
                {'device_id': 'robot-data', 'endpoint': 'data', 'secret': data_secret},
            ]),
            'SIGNALING_ADMIN_PAIRING_CODE_FILE': admin_code_file,
            'SIGNALING_WEB_ROOT': os.path.join(workspace, 'web'),
            'SIGNALING_PORT': str(port),
            'SIGNALING_HOST': '127.0.0.1',
        })
        signaling_log = os.path.join(work, 'signaling.log')
        signaling, signaling_log_file = start_process(
            [options.signaling_python, '-m', 'signaling.app'],
            signaling_log, env=env,
            cwd=os.path.join(workspace, 'deploy', 'vps', 'signaling'))
        result['steps']['signaling_started'] = True
        wait_url(f'http://127.0.0.1:{port}/healthz', timeout=25.0)
        deadline = time.time() + 10.0
        admin_code = ''
        while time.time() < deadline:
            if os.path.isfile(admin_code_file):
                body = open(admin_code_file, 'r', encoding='utf-8').read()
                match = re.search(r'code:\s*([A-Za-z0-9-]+)', body)
                if match:
                    admin_code = match.group(1)
                    break
            time.sleep(0.2)
        record_check('admin_pairing_code_available', bool(admin_code), admin_code_file)

        # Start real AV + Data with the injected signaling configuration.
        launch_log = os.path.join(work, 'robot_webrtc_launch.log')
        launch_args = [
            'ros2', 'launch', 'robot_webrtc', 'robot_webrtc.launch.py',
            'robot_id:=robot',
            'use_av:=true', 'use_data:=true',
            f'signaling_url:=ws://127.0.0.1:{port}/ws',
            'av_device_id:=robot-av',
            f'av_device_secret:={av_secret}',
            'data_device_id:=robot-data',
            f'data_device_secret:={data_secret}',
            f'jwt_secret:={jwt_secret}',
            f'calibration_file:={calibration_file}',
            f'perception_seg_model:={workspace}/models/yolo26n-seg-rk3588.rknn',
            f'perception_depth_model:={workspace}/models/yolo26n-depth-640x480-int8.rknn',
        ]
        launch, launch_log_file = start_process(launch_args, launch_log, env=env)
        result['steps']['av_data_launched'] = True

        # Start headless Chromium for the real console page.
        chrome = options.chrome
        if not os.path.isfile(chrome):
            chrome = shutil.which('chromium') or '/usr/lib/chromium/chromium'
        profile = os.path.join(work, 'chromium-profile')
        os.makedirs(profile, exist_ok=True)
        browser_log = os.path.join(work, 'chromium.log')
        browser, browser_log_file = start_process([
            chrome, '--headless=new', '--no-sandbox', '--disable-gpu',
            '--disable-dev-shm-usage', '--no-first-run',
            f'--remote-debugging-port={options.cdp_port}',
            f'--user-data-dir={profile}',
            '--autoplay-policy=no-user-gesture-required',
            '--ignore-certificate-errors', 'about:blank',
        ], browser_log, env=env)
        version_text = wait_url(
            f'http://127.0.0.1:{options.cdp_port}/json/version', timeout=25.0)
        version = json.loads(version_text)
        result['browser'] = version.get('Browser')
        cdp = Cdp(version['webSocketDebuggerUrl'])
        await cdp.connect()

        base_url = f'http://127.0.0.1:{port}'
        console_url = f'{base_url}/?code={admin_code}&debug=1'
        # Create the target with the URL directly: a freshly started headless
        # Chromium can leave Page.navigate pending while the renderer comes up,
        # and recreating a target with the same one-time admin pairing code would
        # consume the code twice.  Create once, then wait for the console hooks.
        created = await cdp.send(
            'Target.createTarget', {'url': console_url}, timeout=10)
        attached = await cdp.send('Target.attachToTarget', {
            'targetId': created['targetId'], 'flatten': True,
        }, timeout=10)
        admin = {
            'name': 'admin',
            'target_id': created['targetId'],
            'session_id': attached['sessionId'],
            'errors': [], 'console': [], 'logs': [],
        }
        cdp.sessions[admin['session_id']] = admin
        await cdp.send('Runtime.enable', {}, admin['session_id'])
        await cdp.send('Log.enable', {}, admin['session_id'])
        await cdp.send('Page.enable', {}, admin['session_id'])
        await wait_for(
            cdp, admin,
            "(() => { const s = window.__robotConsole?.snapshot(); "
            "return !!(s && s.role === 'admin' && s.data && s.data.authenticated "
            "&& !document.getElementById('console').hidden); })()",
            35, 'admin console ready')
        await bring_to_front(cdp, admin)
        await wait_for(
            cdp, admin,
            "(() => { const s = window.__robotConsole.snapshot(); "
            "return !!(s.signalingState === 'ready' && s.endpoints.av && s.endpoints.data); })()",
            25, 'signaling endpoints online')
        await wait_for(
            cdp, admin, "window.__robotConsole.snapshot().telemetry !== null",
            25, 'telemetry received')
        await wait_for(
            cdp, admin,
            "(() => { const s = window.__robotConsole.snapshot(); "
            "return !!(s.av.pcState === 'connected' && s.av.controlOpen && "
            "s.av.videoTrack && s.av.audioTrack && "
            "s.data.pcState === 'connected' && s.data.channels['telemetry-state'] === 'open' && "
            "s.data.channels.control === 'open'); })()",
            35, 'AV/Data WebRTC connected')
        await wait_for(
            cdp, admin,
            "(() => { const v = document.getElementById('remote-video'); "
            "return !!(v && v.videoWidth > 0 && v.videoHeight > 0); })()",
            30, 'video frames rendering')
        # health is embedded only once per second (or on the first snapshot);
        # capture the embedded object when it carries the calibrated version.
        telemetry_health = None
        health_deadline = time.monotonic() + 30
        while time.monotonic() < health_deadline:
            try:
                candidate = await evaluate(
                    cdp, admin,
                    "(() => { const s = window.__robotConsole.snapshot(); "
                    "return (s.telemetry && s.telemetry.health) ? s.telemetry.health : null; })()")
            except Exception:  # noqa: BLE001
                candidate = None
            if (isinstance(candidate, dict) and
                    candidate.get('calibration_version') == expected_version):
                telemetry_health = candidate
                break
            await asyncio.sleep(0.3)
        if telemetry_health is None:
            raise RuntimeError('timeout waiting for telemetry health with calibration version')

        before = await evaluate(cdp, admin,
            "(() => { const v = document.getElementById('remote-video'); "
            "return { t: v.currentTime, w: v.videoWidth, h: v.videoHeight, rs: v.readyState }; })()")
        await asyncio.sleep(2.0)
        after = await evaluate(cdp, admin,
            "(() => { const v = document.getElementById('remote-video'); "
            "return { t: v.currentTime, w: v.videoWidth, h: v.videoHeight, rs: v.readyState }; })()")
        state = await snapshot(cdp, admin)
        record_check('console_role_admin', state.get('role') == 'admin', state.get('role'))
        record_check('signaling_ready', state.get('signalingState') == 'ready',
                     state.get('signalingState'))
        record_check('endpoints_online', bool((state.get('endpoints') or {}).get('av')) and
                     bool((state.get('endpoints') or {}).get('data')),
                     state.get('endpoints'))
        record_check('av_webrtc_connected',
                     state['av']['pcState'] == 'connected' and state['av']['controlOpen'] and
                     state['av']['videoTrack'] and state['av']['audioTrack'],
                     {k: state['av'][k] for k in (
                         'pcState', 'controlOpen', 'videoTrack', 'audioTrack', 'mediaState')})
        record_check('data_webrtc_authenticated',
                     state['data']['pcState'] == 'connected' and state['data']['authenticated'] and
                     state['data']['channels'].get('telemetry-state') == 'open',
                     state['data'])
        record_check('video_frames_advancing',
                     after['w'] > 0 and after['h'] > 0 and after['t'] > before['t'],
                     {'before': before, 'after': after})
        record_check('telemetry_calibration_version',
                     telemetry_health.get('calibration_version') == expected_version,
                     telemetry_health.get('calibration_version'))
        record_check('telemetry_services_present',
                     isinstance(telemetry_health.get('services'), dict) and
                     telemetry_health.get('services', {}).get('av') in ('ok', 'degraded'),
                     telemetry_health.get('services'))
        result['measurements'] = {
            'video_before': before,
            'video_after': after,
            'av': {k: state['av'].get(k) for k in (
                'pcState', 'controlOpen', 'videoTrack', 'audioTrack', 'mediaState')},
            'data': state['data'],
            'endpoints': state.get('endpoints'),
            'telemetry_health': telemetry_health,
            'telemetry_seq': (state.get('telemetry') or {}).get('seq'),
        }
        result['console_errors']['admin'] = admin['errors']
        result['console_logs_tail'] = admin['logs'][-20:]
        record_check('no_browser_console_errors', not admin['errors'], admin['errors'])
        # Save a screenshot of the connected console for the evidence record.
        try:
            shot = await cdp.send('Page.captureScreenshot', {'format': 'png'}, admin['session_id'])
            import base64
            screenshot_path = options.screenshot or os.path.join(
                os.path.dirname(os.path.abspath(options.output)) if options.output else work,
                'demo_console.png')
            os.makedirs(os.path.dirname(os.path.abspath(screenshot_path)), exist_ok=True)
            with open(screenshot_path, 'wb') as handle:
                handle.write(base64.b64decode(shot.get('data', '')))
            result['screenshot'] = screenshot_path
        except Exception as error:  # noqa: BLE001
            result['screenshot_error'] = repr(error)
    except Exception as error:  # noqa: BLE001
        import traceback
        errors.append('exception: ' + repr(error))
        result['traceback'] = traceback.format_exc()
        if cdp is not None and admin is not None:
            try:
                result['failure_snapshot'] = await snapshot(cdp, admin)
            except Exception as snap_error:  # noqa: BLE001
                result['failure_snapshot_error'] = repr(snap_error)
            result['console_errors']['admin'] = admin['errors']
            result['console_logs_tail'] = admin['logs'][-30:]
            try:
                result['console_visibility'] = await evaluate(
                    cdp, admin,
                    "({consoleHidden: document.getElementById('console').hidden, "
                    "loginHidden: document.getElementById('login').hidden, "
                    "hasDebug: !!window.__robotConsole, "
                    "role: window.__robotConsole?.snapshot()?.role})")
            except Exception as vis_error:  # noqa: BLE001
                result['console_visibility_error'] = repr(vis_error)
    finally:
        try:
            if cdp is not None and cdp.ws is not None:
                await cdp.ws.close()
        except Exception:
            pass
        stop_process(browser, None)
        stop_process(launch, None)
        stop_process(signaling, None)
        for path, key in ((signaling_log, 'signaling_log'), (launch_log, 'launch_log'),
                          (browser_log, 'browser_log')):
            if path and os.path.isfile(path):
                try:
                    result[key] = redact_log(
                        open(path, 'r', encoding='utf-8', errors='ignore').read()[-3000:])
                except OSError:
                    pass
        shutil.rmtree(work, ignore_errors=True)
    result['errors'] = errors
    result['passed'] = not errors
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--workspace', default='/home/cat/work/robot-webrtc')
    parser.add_argument('--calibration-file', default='~/robot-calibration/calibration.yaml')
    parser.add_argument('--signaling-python', default='/home/cat/work/t23-signaling-venv/bin/python')
    parser.add_argument('--port', type=int, default=18080)
    parser.add_argument('--cdp-port', type=int, default=9222)
    parser.add_argument('--chrome', default='/usr/lib/chromium/chromium')
    parser.add_argument('--screenshot', default='')
    parser.add_argument('--output', default='')
    args = parser.parse_args()
    result = asyncio.run(run(args))
    text = json.dumps(result, ensure_ascii=False, indent=2)
    if args.output:
        os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
        with open(args.output, 'w', encoding='utf-8') as handle:
            handle.write(text + '\n')
    print(text)
    return 0 if result.get('passed') else 1


if __name__ == '__main__':
    sys.exit(main())
