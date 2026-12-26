# Shared Chromium DevTools Protocol helpers for the Web console acceptance
# drivers (ticket 16 and ticket 17).  Board-side scripts import this module
# from tools/webrtc/common/cdp_console.py.
import asyncio
import json
import time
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
                'text': details.get('text', '') + ' ' +
                    (details.get('exception') or {}).get('description', ''),
            })
        elif method == 'Runtime.consoleAPICalled':
            kind = params.get('type')
            text = ' '.join(str(arg.get('value', arg.get('description', '')))
                            for arg in params.get('args', []))
            ctx['console'].append({'type': kind, 'text': text})
            if kind in ('error', 'assert'):
                ctx['errors'].append({'kind': f'console.{kind}', 'text': text})
        elif method == 'Log.entryAdded':
            entry = params.get('entry', {})
            ctx['logs'].append({'level': entry.get('level'), 'text': entry.get('text')})
            if entry.get('level') == 'error':
                ctx['errors'].append({'kind': 'log.error', 'text': entry.get('text')})

    async def send(self, method, params=None, session_id=None, timeout=20):
        mid = self.next_id
        self.next_id += 1
        future = asyncio.get_running_loop().create_future()
        self.pending[mid] = future
        payload = {'id': mid, 'method': method, 'params': params or {}}
        if session_id:
            payload['sessionId'] = session_id
        await self.ws.send(json.dumps(payload))
        try:
            return await asyncio.wait_for(future, timeout)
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


async def evaluate(cdp, ctx, expression, await_promise=True, timeout=20):
    response = await cdp.send('Runtime.evaluate', {
        'expression': expression,
        'awaitPromise': await_promise,
        'returnByValue': True,
    }, ctx['session_id'], timeout)
    if 'exceptionDetails' in response:
        details = response['exceptionDetails']
        raise RuntimeError(f"evaluate failed: {details.get('text')} "
                           f"{(details.get('exception') or {}).get('description', '')}")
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
                          f"(() => {{ const n = document.getElementById({json.dumps(element_id)}); if (!n) return false; n.click(); return true; }})()")


async def bring_to_front(cdp, ctx):
    await cdp.send('Page.bringToFront', {}, ctx['session_id'])
    await wait_for(cdp, ctx, "document.visibilityState === 'visible'", 5, f"{ctx['name']} visible")
    await asyncio.sleep(0.3)


def check(condition, message, details=None):
    if not condition:
        suffix = '' if details is None else f' ({json.dumps(details, ensure_ascii=False)[:800]})'
        raise RuntimeError(f'check failed: {message}{suffix}')

