#!/usr/bin/env python3
"""Ticket 21 browser acceptance for the Web latency panel (headless Chromium).

Serves web/ locally, opens the real console page with ?debug=1, feeds synthetic
av-control media_stats / telemetry messages through the debug-only hooks, and
checks the rendered DOM: e2e p95 color classes (yellow >200, red >300), robot
video stages, AI branch segments, audio, control separation and the recent
30-frame table.  No robot camera or signaling server is required; the
measurement chain itself is covered by gtest + latency_probe evidence.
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


def stage(p50, p95, p99, count=120):
    return {'count': count, 'last_ms': p50, 'mean_ms': p50,
            'p50_ms': p50, 'p95_ms': p95, 'p99_ms': p99}


def media_stats(e2e_p95, e2e_p50=150.0, e2e_p99=None, ai_total_p95=999.0):
    e2e_p99 = e2e_p99 if e2e_p99 is not None else e2e_p95 + 20.0
    frames = []
    for i in range(30):
        cap = 1000.0 + i * 33.333
        frames.append({
            'id': 100 + i, 'rtp': (1234560000 + i * 3000) & 0xffffffff,
            'cap': round(cap, 2), 'eis': round(cap + 2.5, 2),
            'e0': round(cap + 3.5, 2), 'e1': round(cap + 11.5, 2),
            's0': round(cap + 12.5, 2), 's1': round(cap + 13.0, 2),
        })
    return {
        'type': 'media_stats', 'schema_version': 1, 'seq': 7,
        'timestamp_mono_ns': 9_000_000_000, 'window_ms': 5000,
        'quality': {'valid': True, 'level': 0, 'width': 1536, 'height': 864,
                    'fps': 30, 'bitrate_bps': 4_000_000},
        'video': {
            'frames': 3000,
            'stages_ms': {
                'capture_to_eis': stage(2.0, 3.0, 4.0),
                'eis_to_encode': stage(1.0, 2.0, 3.0),
                'encode': stage(8.0, 12.5, 15.0),
                'encode_to_send': stage(1.0, 2.0, 3.0),
                'send_queue': stage(1.0, 2.0, 3.0),
                'send': stage(0.4, 0.8, 1.0),
            },
        },
        'audio': {
            'media': {'enabled': True, 'available': True},
            'packets_encoded': 100, 'packets_sent': 99, 'bytes_sent': 8000,
            'packets_received': 10, 'bytes_received': 800,
            'stages_ms': {
                'capture_to_encode': stage(13.0, 15.0, 18.0, 99),
                'encode_to_send': stage(1.0, 2.0, 3.0, 99),
            },
            'browser_e2e': {'valid': True, 'e2e_ms': 185.0,
                            'jitter_buffer_ms': 60.0, 'decode_ms': 0.0,
                            'playout_ms': 0.0, 'fps': 0.0,
                            'packets_received': 500, 'packets_lost': 1},
        },
        'ai': {
            'available': True, 'frames': 250, 'frames_dropped_ttl': 2,
            'stages_ms': {
                'dispatch_wait': stage(2.0, 3.0, 4.0),
                'seg_prepare': stage(1.0, 2.0, 3.0),
                'seg': stage(35.0, 50.0, 60.0),
                'depth_prepare': stage(1.0, 2.0, 3.0),
                'depth': stage(40.0, 55.0, 65.0),
                'join_wait': stage(70.0, 85.0, 95.0),
                'postprocess': stage(8.0, 12.0, 15.0),
                'tracking': stage(1.0, 2.0, 3.0),
                'fusion': stage(2.0, 3.0, 4.0),
                'compensation': stage(0.5, 1.0, 2.0),
                'publish': stage(0.5, 1.0, 2.0),
                'total': stage(80.0, ai_total_p95, ai_total_p95 + 10.0),
            },
        },
        'rtp': {'video': {'packets_sent': 120, 'bytes_sent': 90000},
                'audio': {'packets_sent': 99, 'bytes_sent': 8000}},
        'rtcp': {'video': {'sr_sent': 3}, 'audio': {'sr_sent': 2}},
        'browser_e2e': {
            'valid': True, 'session_id': 'op-1', 'report_count': 9,
            'age_ms': 100, 'jitter_buffer_ms': 10.0, 'decode_ms': 5.0,
            'video_buffer_ms': 0.0, 'total_playback_ms': 15.0,
            'rtt_ms': 30.0, 'packet_loss': 0.01, 'packet_loss_percent': 1.0,
            'fps': 29.5, 'frames_decoded': 100, 'frames_dropped': 2,
            'frame_drop_delta': 0,
            'e2e_ms': stage(e2e_p50, e2e_p95, e2e_p99, 150),
        },
        'clock': {'valid': True, 'offset_ms': 123.4, 'uncertainty_ms': 0.8,
                  'samples': 10, 'age_ms': 500},
        'frames': frames,
    }


async def run(args):
    web_root = Path(args.web_root).resolve()
    chrome = args.chrome
    if not (web_root / 'index.html').is_file():
        raise RuntimeError(f'web root missing index.html: {web_root}')
    profile = f'/tmp/t21-latency-chrome-{os.getpid()}'
    shutil.rmtree(profile, ignore_errors=True)
    chrome_log = open(f'/tmp/t21_latency_chrome_{os.getpid()}.log', 'w')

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
    result = {'schema': 'ticket21-latency-panel-acceptance-v1',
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
        # A freshly started headless Chromium can reject the first navigation
        # while its renderer is still coming up.  Retry with short bounded
        # CDP timeouts instead of sleeping for an arbitrary startup interval.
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
                    'name': 'latency-panel',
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
            "window.__robotConsole && typeof window.__robotConsole.feedAvControl === 'function'",
            15, 'console debug hooks')
        await evaluate(cdp, ctx, 'window.__robotConsole.feedTelemetryState(' + json.dumps({
            'schema_version': 1, 'seq': 1,
            'vehicle': {'control_latency_p95_ms': 21.5, 'arbiter_latency_p95_ms': 4.25},
        }) + ')')

        async def feed(stats):
            await evaluate(
                cdp, ctx,
                'window.__robotConsole.feedAvControl(' + json.dumps(stats) + ')')

        async def wait_text(element_id, needle, timeout=5):
            await wait_for(
                cdp, ctx,
                f"(document.getElementById({json.dumps(element_id)})?.textContent || '')"
                f".includes({json.dumps(needle)})",
                timeout, f'{element_id} contains {needle!r}')

        async def wait_class(element_id, class_name, timeout=5):
            await wait_for(
                cdp, ctx,
                f"(document.getElementById({json.dumps(element_id)})?.className || '')"
                f".includes({json.dumps(class_name)})",
                timeout, f'{element_id} has class {class_name}')

        async def dom_text(element_id):
            return await evaluate(
                cdp, ctx,
                f"document.getElementById({json.dumps(element_id)})?.textContent || ''")

        async def dom_class(element_id):
            return await evaluate(
                cdp, ctx,
                f"document.getElementById({json.dumps(element_id)})?.className || ''")

        # 1) yellow: e2e p95=250; AI total=999 must not leak into e2e.
        await feed(media_stats(250.0, ai_total_p95=999.0))
        await wait_text('latency-e2e', 'p95 250.00')
        await wait_class('latency-e2e', 'latency-warn')
        text = await dom_text('latency-e2e')
        klass = await dom_class('latency-e2e')
        check('p95 250.00' in text and 'latency-warn' in klass,
              'e2e p95=250 renders yellow warn class', {'text': text, 'class': klass})
        check('999.00' not in text, 'AI total is not mixed into e2e text', text)
        video = await dom_text('latency-video-stages')
        check('编码→发送' in video and '发送  p50' in video,
              'video stages include send stage', video)
        ai = await dom_text('latency-ai-stages')
        check('seg 推理' in ai and 'p95 50.00' in ai,
              'AI branch shows model segment rows', ai)
        check('总时延(SOF→发布)' in ai and 'p95 999.00' in ai,
              'AI total stage is displayed separately', ai)
        audio = await dom_text('latency-audio')
        check('p95 15.00' in audio and '浏览器音频 e2e 185.0 ms' in audio,
              'audio robot and browser e2e are separate', audio)
        control = await dom_text('latency-control')
        check('21.50 ms' in control and '不计入媒体 e2e' in control,
              'control latency comes from telemetry and is separate', control)
        frames = await dom_text('latency-frames')
        check('#100' in frames and '#129' in frames and '13.00' in frames,
              'recent 30-frame table is rendered', frames[:200])
        result['checks']['warn_250'] = {'e2e': text, 'class': klass,
                                         'video': video, 'ai': ai,
                                         'audio': audio, 'control': control,
                                         'frames_head': frames[:120]}

        # 2) red: e2e p95=350.
        await feed(media_stats(350.0))
        await wait_text('latency-e2e', 'p95 350.00')
        await wait_class('latency-e2e', 'latency-danger')
        text = await dom_text('latency-e2e')
        klass = await dom_class('latency-e2e')
        check('p95 350.00' in text and 'latency-danger' in klass,
              'e2e p95=350 renders red danger class', {'text': text, 'class': klass})
        result['checks']['danger_350'] = {'e2e': text, 'class': klass}

        # 3) normal: e2e p95=120 -> ok.
        await feed(media_stats(120.0))
        await wait_text('latency-e2e', 'p95 120.00')
        await wait_class('latency-e2e', 'latency-ok')
        text = await dom_text('latency-e2e')
        klass = await dom_class('latency-e2e')
        check('p95 120.00' in text and 'latency-ok' in klass,
              'e2e p95=120 renders ok class', {'text': text, 'class': klass})
        result['checks']['ok_120'] = {'e2e': text, 'class': klass}

        # 4) AI unavailable keeps a clear separate message.
        stats = media_stats(120.0)
        stats['ai'] = {'available': False, 'frames': 0, 'frames_dropped_ttl': 0,
                       'stages_ms': {}}
        await feed(stats)
        await wait_text('latency-ai-stages', '未启用或未上报')
        ai = await dom_text('latency-ai-stages')
        check('未启用或未上报' in ai and '不计入视频 e2e' in ai,
              'AI unavailable is explicit and not merged into video e2e', ai)
        result['checks']['ai_unavailable'] = ai

        errors = list(ctx['errors'])
        result['console_errors'] = errors
        check(not errors, 'browser console has no errors', errors)
        result['passed'] = True
        result['finished_at'] = utc_now()
        return result
    finally:
        if cdp is not None and cdp.ws is not None:
            try:
                await cdp.ws.close()
            except Exception:
                pass
        for process in (browser,):
            if process is None:
                continue
            try:
                process.terminate()
                process.wait(timeout=5)
            except Exception:
                try:
                    process.kill()
                except Exception:
                    pass
        http_server.shutdown()
        http_server.server_close()
        chrome_log.close()
        shutil.rmtree(profile, ignore_errors=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--web-root', default='/home/cat/work/robot-webrtc/web')
    parser.add_argument('--chrome', default='/usr/lib/chromium/chromium')
    parser.add_argument('--http-port', type=int, default=8771)
    parser.add_argument('--cdp-port', type=int, default=9231)
    parser.add_argument('--attach-cdp', action='store_true',
                        help='use an already running Chromium on --cdp-port')
    parser.add_argument('--out', help='optional JSON result path')
    args = parser.parse_args(argv)
    try:
        result = asyncio.run(run(args))
        code = 0
    except Exception as error:
        result = {'schema': 'ticket21-latency-panel-acceptance-v1',
                  'finished_at': utc_now(), 'passed': False, 'error': str(error)}
        code = 1
    text = json.dumps(result, ensure_ascii=False, indent=2)
    if args.out:
        with open(args.out, 'w', encoding='utf-8') as handle:
            handle.write(text + '\n')
    print(text)
    return code


if __name__ == '__main__':
    sys.exit(main())
