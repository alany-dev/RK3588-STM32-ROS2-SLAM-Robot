#!/usr/bin/env python3
"""Ticket 22 browser acceptance for the Web degradation panel.

Serves web/ locally, opens the real console page with ?debug=1, feeds a
schema-v2 telemetry-state with structured degraded_reason entries through the
debug hook, and checks the rendered DOM: reason + since time + last error +
recovery action + manual hold, structured services, role-gated manual
hold/retry/auto buttons, and that clicking a button issues the media action log.
No robot camera or signaling server is required; the AV/Data protocol and
fallback chains are covered by gtest and the board fault-injection script.
"""
import argparse
import asyncio
import functools
import http.server
import json
import os
import shutil
import subprocess
import sys
import threading
import time
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'common'))
from cdp_console import Cdp, evaluate, wait_for, check, utc_now


def telemetry(seq, entries):
    return {
        'schema_version': 2, 'seq': seq, 'ts_mono_ms': 1000, 'ts_epoch_ms': 2000,
        'session_role': 'operator', 'degraded_reason': entries,
        'health': {
            'cpu': {'avg_percent': 20.0, 'per_core': [10.0, 10.0]},
            'npu': {'util_percent': 0.0, 'freq_mhz': 1000},
            'memory': {'used_mb': 1000, 'total_mb': 7914},
            'temperature_c': [45.0],
            'network': {'rx_bps': 0, 'tx_bps': 0, 'rtt_ms': 0},
            'services': {
                'av': 'degraded', 'data': 'ok', 'rkaiq': 'ok', 'can0': 'ok',
                'audio': 'degraded', 'encoder': 'degraded', 'npu': 'ok',
                'capture': 'degraded', 'isp': 'ok', 'rga': 'ok', 'eis': 'ok',
                'mpp': 'degraded', 'rknn': 'ok', 'webrtc': 'ok',
            },
            'uptime_s': 60,
        },
    }


async def run(args):
    web_root = Path(args.web_root).resolve()
    chrome = args.chrome
    if not (web_root / 'index.html').is_file():
        raise RuntimeError(f'web root missing index.html: {web_root}')
    profile = f'/tmp/t22-degrade-chrome-{os.getpid()}'
    shutil.rmtree(profile, ignore_errors=True)
    chrome_log = open(f'/tmp/t22_degrade_chrome_{os.getpid()}.log', 'w')

    class StaticHandler(http.server.SimpleHTTPRequestHandler):
        def do_GET(self):
            if self.path.split('?', 1)[0] == '/healthz':
                body = json.dumps({'status': 'ok', 'robot_id': 'fixture'}).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            super().do_GET()

        def log_message(self, format_string, *values):
            return

    handler = functools.partial(StaticHandler, directory=str(web_root))
    http_server = http.server.ThreadingHTTPServer(('127.0.0.1', args.http_port), handler)
    threading.Thread(target=http_server.serve_forever, daemon=True).start()
    browser = None
    if not args.attach_cdp:
        browser = subprocess.Popen(
            [chrome, '--headless=new', '--no-sandbox', '--disable-gpu',
             '--disable-dev-shm-usage', '--no-first-run',
             f'--remote-debugging-port={args.cdp_port}',
             f'--user-data-dir={profile}',
             '--autoplay-policy=no-user-gesture-required', 'about:blank'],
            stdout=chrome_log, stderr=subprocess.STDOUT)
    result = {'schema': 'ticket22-degradation-panel-acceptance-v1',
              'started_at': utc_now(), 'checks': {}, 'errors': []}
    cdp = None
    try:
        http_deadline = time.monotonic() + 10
        while time.monotonic() < http_deadline:
            try:
                with urllib.request.urlopen(
                    f'http://127.0.0.1:{args.http_port}/index.html', timeout=1) as response:
                    if response.status == 200:
                        break
            except Exception:
                await asyncio.sleep(0.2)
        else:
            raise RuntimeError('local static HTTP server did not start')
        deadline = time.monotonic() + 15
        ws_url = None
        while time.monotonic() < deadline:
            try:
                with urllib.request.urlopen(
                    f'http://127.0.0.1:{args.cdp_port}/json/version', timeout=1) as response:
                    ws_url = json.load(response).get('webSocketDebuggerUrl')
                    if ws_url:
                        break
            except Exception:
                await asyncio.sleep(0.2)
        if not ws_url:
            raise RuntimeError('Chromium DevTools endpoint did not start')
        cdp = Cdp(ws_url)
        await cdp.connect()
        console_url = f'http://127.0.0.1:{args.http_port}/index.html?debug=1'
        nav_deadline = time.monotonic() + 45
        ctx = None
        last_error = None
        while time.monotonic() < nav_deadline:
            try:
                created = await cdp.send(
                    'Target.createTarget', {'url': 'about:blank'}, timeout=5)
                attached = await cdp.send('Target.attachToTarget', {
                    'targetId': created['targetId'], 'flatten': True,
                }, timeout=5)
                candidate = {
                    'name': 'degradation-panel',
                    'target_id': created['targetId'],
                    'session_id': attached['sessionId'],
                    'errors': [], 'console': [], 'logs': [],
                }
                cdp.sessions[candidate['session_id']] = candidate
                await cdp.send('Runtime.enable', {}, candidate['session_id'])
                await cdp.send('Log.enable', {}, candidate['session_id'])
                await cdp.send('Page.enable', {}, candidate['session_id'])
                await cdp.send('Page.navigate', {'url': console_url},
                               candidate['session_id'], timeout=8)
                ctx = candidate
                break
            except Exception as error:
                last_error = error
                await asyncio.sleep(0.2)
        if ctx is None:
            raise RuntimeError(f'console navigation did not become ready: {last_error}')
        await wait_for(
            cdp, ctx,
            "window.__robotConsole && typeof window.__robotConsole.feedTelemetryState === 'function'",
            15, 'console debug hooks')

        entries = [
            {
                'reason': 'encode_sw_fallback', 'code': 'encode_sw_fallback',
                'service': 'mpp', 'since_ts': 1766556000123,
                'last_error': 'MPP init failed',
                'recovery_action': 'probe MPP primary', 'manual_hold': False,
            },
            {
                'reason': 'capture_v4l2_mmap', 'code': 'capture_v4l2_mmap',
                'service': 'capture', 'since_ts': 1766556001000,
                'last_error': 'DQBUF error',
                'recovery_action': 'probe V4L2 DMABUF primary',
                'manual_hold': False,
            },
            {
                'reason': 'audio_half_duplex', 'code': 'audio_half_duplex',
                'service': 'audio', 'since_ts': 1766556002000,
                'last_error': 'AEC unavailable',
                'recovery_action': 'retry AEC', 'manual_hold': True,
            },
        ]
        await evaluate(
            cdp, ctx,
            'window.__robotConsole.feedTelemetryState(' +
            json.dumps(telemetry(1, entries)) + ')')

        async def dom_text(element_id):
            return await evaluate(
                cdp, ctx,
                f"document.getElementById({json.dumps(element_id)})?.textContent || ''")

        async def dom_prop(element_id, prop):
            return await evaluate(
                cdp, ctx,
                f"(() => {{ const n = document.getElementById({json.dumps(element_id)});"
                f" return n ? n[{json.dumps(prop)}] : null; }})()")

        await wait_for(
            cdp, ctx,
            "(document.getElementById('degradation-list')?.textContent || '')"
            ".includes('mpp=encode_sw_fallback')", 5, 'degradation list')
        text = await dom_text('degradation-list')
        check('mpp=encode_sw_fallback' in text and '自 ' in text,
              'degradation list shows reason and since time', text)
        check('MPP init failed' in text and 'probe MPP primary' in text,
              'degradation list shows last_error and recovery_action', text)
        check('audio=audio_half_duplex' in text and '手动保持' in text,
              'degradation list shows manual hold', text)
        banner = await dom_text('degraded-banner')
        check('降级:' in banner and 'mpp=encode_sw_fallback' in banner,
              'banner shows structured reason', banner)
        services = await dom_text('status-services')
        check('capture=degraded' in services and 'mpp=degraded' in services and
              'webrtc=ok' in services,
              'services panel includes ticket 22 stage statuses', services)
        check((await dom_text('status-degraded')).strip() == '降级',
              'status-degraded shows degraded', await dom_text('status-degraded'))

        row_hidden = await evaluate(
            cdp, ctx,
            "document.getElementById('degrade-hold-btn')?.closest('[data-roles]')?.hidden")
        check(row_hidden is True, 'manual buttons hidden before operator/admin auth',
              row_hidden)
        await evaluate(
            cdp, ctx, "window.__robotConsole.setDebugRole('operator')")
        await evaluate(
            cdp, ctx,
            'window.__robotConsole.feedTelemetryState(' +
            json.dumps(telemetry(2, entries)) + ')')
        await wait_for(
            cdp, ctx,
            "(() => { const n = document.getElementById('degrade-hold-btn');"
            " const row = n?.closest('[data-roles]');"
            " return row && row.hidden === false && n.disabled === false; })()",
            5, 'operator media buttons enabled')
        caps = await evaluate(cdp, ctx, "window.__robotConsole.snapshot().caps")
        check(caps.get('canMediaAction') is True, 'operator canMediaAction true', caps)
        await evaluate(cdp, ctx, "document.getElementById('degrade-hold-btn').click()")
        await wait_for(
            cdp, ctx,
            "(window.__robotConsole.snapshot().logs || []).some("
            "(line) => line.includes('媒体降级 保持兜底'))",
            5, 'hold button click path')
        logs = await evaluate(cdp, ctx, "window.__robotConsole.snapshot().logs")
        check(any('媒体降级 保持兜底' in line for line in logs),
              'clicking hold goes through requestMediaAction', logs[-4:])
        await evaluate(cdp, ctx, "window.__robotConsole.setDebugRole('viewer')")
        await wait_for(
            cdp, ctx,
            "document.getElementById('degrade-hold-btn')?.closest('[data-roles]')?.hidden === true",
            5, 'viewer buttons hidden')
        result['checks'] = {
            'degradation_list': text, 'banner': banner, 'services': services,
            'operator_caps': caps, 'logs_tail': logs[-4:],
        }
    except Exception as error:
        result['errors'].append(str(error))
    finally:
        if cdp is not None and cdp.ws is not None:
            try:
                await cdp.ws.close()
            except Exception:
                pass
        if browser is not None:
            browser.terminate()
            try:
                browser.wait(timeout=5)
            except subprocess.TimeoutExpired:
                browser.kill()
        http_server.shutdown()
        http_server.server_close()
        chrome_log.close()
        shutil.rmtree(profile, ignore_errors=True)
        result['finished_at'] = utc_now()
        Path(args.output).parent.mkdir(parents=True, exist_ok=True)
        Path(args.output).write_text(
            json.dumps(result, ensure_ascii=False, indent=2) + '\n',
            encoding='utf-8')
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 1 if result['errors'] else 0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--web-root', default=str(Path(__file__).resolve().parents[3] / 'web'))
    parser.add_argument('--chrome', default='/usr/lib/chromium/chromium')
    parser.add_argument('--http-port', type=int, default=8765)
    parser.add_argument('--cdp-port', type=int, default=9335)
    parser.add_argument('--attach-cdp', action='store_true')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    return asyncio.run(run(args))


if __name__ == '__main__':
    sys.exit(main())
