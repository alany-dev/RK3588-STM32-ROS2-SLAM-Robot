#!/usr/bin/env python3
# Ticket 18 board acceptance: Web map goal/cruise drafting, send/cancel pairing,
# Nav2 echo/gating and role revocation driven through Chromium CDP.
import argparse
import asyncio
import json
import math
import re
import sys
import time
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'common'))
from cdp_console import (
    Cdp, open_target, evaluate, wait_for, snapshot, click, bring_to_front, check,
    utc_now,
)

MAP_PADDING = 12.0


def map_viewport(snapshot_meta, canvas_w, canvas_h):
    world_w = snapshot_meta['width'] * snapshot_meta['resolution']
    world_h = snapshot_meta['height'] * snapshot_meta['resolution']
    usable_w = max(1.0, canvas_w - MAP_PADDING * 2)
    usable_h = max(1.0, canvas_h - MAP_PADDING * 2)
    scale = min(usable_w / world_w, usable_h / world_h)
    offset_x = MAP_PADDING + (usable_w - world_w * scale) / 2 - snapshot_meta['originX'] * scale
    offset_y = MAP_PADDING + (usable_h - world_h * scale) / 2 + (snapshot_meta['originY'] + world_h) * scale
    return offset_x, offset_y, scale


def world_to_canvas_local(snapshot_meta, canvas_w, canvas_h, world_x, world_y):
    offset_x, offset_y, scale = map_viewport(snapshot_meta, canvas_w, canvas_h)
    return offset_x + world_x * scale, offset_y - world_y * scale


def odom_to_map(point, transform):
    yaw = transform['yaw']
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    return {
        'x': transform['x'] + cos_yaw * point['x'] - sin_yaw * point['y'],
        'y': transform['y'] + sin_yaw * point['x'] + cos_yaw * point['y'],
    }


def close_point(actual, expected, tolerance):
    return (abs(actual['x'] - expected['x']) <= tolerance and
            abs(actual['y'] - expected['y']) <= tolerance)


async def click_canvas_local(cdp, ctx, element_id, local_x, local_y):
    rect = await evaluate(cdp, ctx, f"""(() => {{
      if (window.__robotConsole && typeof window.__robotConsole.redraw === 'function') {{
        window.__robotConsole.redraw();
      }}
      const c = document.getElementById({json.dumps(element_id)});
      if (!c) return null;
      c.scrollIntoView({{ block: 'center' }});
      const r = c.getBoundingClientRect();
      return {{ left: r.left, top: r.top, width: r.width, height: r.height, vh: window.innerHeight }};
    }})()""")
    check(rect and rect['width'] > 50 and rect['height'] > 50,
          f'{element_id} canvas has a usable size', rect)
    client_x = rect['left'] + local_x
    client_y = rect['top'] + local_y
    if client_y < 0 or client_y > rect['vh']:
        await evaluate(cdp, ctx, f"window.scrollBy(0, {client_y - rect['vh'] / 2}); true")
        rect = await evaluate(cdp, ctx, f"""(() => {{
          const r = document.getElementById({json.dumps(element_id)}).getBoundingClientRect();
          return {{ left: r.left, top: r.top, width: r.width, height: r.height, vh: window.innerHeight }};
        }})()""")
        client_x = rect['left'] + local_x
        client_y = rect['top'] + local_y
    await cdp.send('Input.dispatchMouseEvent', {
        'type': 'mouseMoved', 'x': client_x, 'y': client_y,
    }, ctx['session_id'])
    await cdp.send('Input.dispatchMouseEvent', {
        'type': 'mousePressed', 'x': client_x, 'y': client_y,
        'button': 'left', 'clickCount': 1,
    }, ctx['session_id'])
    await cdp.send('Input.dispatchMouseEvent', {
        'type': 'mouseReleased', 'x': client_x, 'y': client_y,
        'button': 'left', 'clickCount': 1,
    }, ctx['session_id'])
    return {'client_x': client_x, 'client_y': client_y, 'local_x': local_x, 'local_y': local_y,
            'rect': rect}


async def click_canvas_world(cdp, ctx, kind, world_x, world_y):
    state = await snapshot(cdp, ctx)
    meta = state['maps'][kind]
    element_id = 'global-map' if kind == 'global' else 'local-map'
    # Compute local coordinates using the canvas size, which is stable before
    # and after scrollIntoView; this mirrors computeMapViewport in the console.
    rect = await evaluate(cdp, ctx, f"""(() => {{
      const c = document.getElementById({json.dumps(element_id)});
      c.scrollIntoView({{ block: 'center' }});
      const r = c.getBoundingClientRect();
      return {{ left: r.left, top: r.top, width: r.width, height: r.height }};
    }})()""")
    local_x, local_y = world_to_canvas_local(meta, rect['width'], rect['height'], world_x, world_y)
    check(-1 <= local_x <= rect['width'] + 1 and -1 <= local_y <= rect['height'] + 1,
          f'{kind} click target is inside the canvas',
          {'local_x': local_x, 'local_y': local_y, 'rect': rect})
    return await click_canvas_local(cdp, ctx, element_id, local_x, local_y)


async def add_map_point(cdp, ctx, kind, world_x, world_y, expected_len):
    before = (await snapshot(cdp, ctx))['nav']['draft']
    await click_canvas_world(cdp, ctx, kind, world_x, world_y)
    await wait_for(cdp, ctx,
                   f"window.__robotConsole.snapshot().nav.draft.length === {expected_len}",
                   5, f'{kind} map draft has {expected_len} point(s)')
    after = (await snapshot(cdp, ctx))['nav']['draft']
    return before, after


async def click_dom(cdp, ctx, selector):
    clicked = await evaluate(cdp, ctx, f"""(() => {{
      if (window.__robotConsole && typeof window.__robotConsole.redraw === 'function') {{
        window.__robotConsole.redraw();
      }}
      const node = document.querySelector({json.dumps(selector)});
      if (!node || node.disabled) return false;
      node.click();
      return true;
    }})()""")
    check(clicked is True, f'clicked enabled {selector}')


async def nav_ui(cdp, ctx):
    return await evaluate(cdp, ctx, """(() => {
      if (window.__robotConsole && typeof window.__robotConsole.redraw === 'function') {
        window.__robotConsole.redraw();
      }
      const s = window.__robotConsole.snapshot();
      const caps = s.caps || {};
      const button = (id) => {
        const node = document.getElementById(id);
        return node ? { disabled: node.disabled, title: node.title, text: node.textContent } : null;
      };
      const items = [...document.querySelectorAll('#nav-draft-list li')].map((li) => ({
        text: li.textContent,
        buttons: [...li.querySelectorAll('button')].map((b) => ({
          action: b.dataset.navAction, index: b.dataset.index,
          disabled: b.disabled, title: b.title,
        })),
      }));
      const telemetry = s.telemetry || {};
      return {
        role: s.role,
        caps: {
          canEditNav: caps.canEditNav, editNavReason: caps.editNavReason,
          canNavCommand: caps.canNavCommand, navReason: caps.navReason,
          canNavCancel: caps.canNavCancel, navCancelReason: caps.navCancelReason,
        },
        nav: s.nav,
        control: s.control,
        telemetryNav: telemetry.nav || null,
        navReasonText: document.getElementById('nav-reason').textContent,
        navCancelReasonText: document.getElementById('nav-cancel-reason').textContent,
        navEditReasonText: document.getElementById('nav-edit-reason').textContent,
        navDraftSummary: document.getElementById('nav-draft-summary').textContent,
        navDraftItems: items,
        navStateText: document.getElementById('nav-state').textContent,
        navGoalText: document.getElementById('nav-goal').textContent,
        navRouteText: document.getElementById('nav-route').textContent,
        navCurrentText: document.getElementById('nav-current-waypoint').textContent,
        navFailureText: document.getElementById('nav-failure').textContent,
        navResultText: document.getElementById('nav-result').textContent,
        navEditorHidden: document.querySelector('.nav-editor')?.hidden,
        buttons: {
          sendGoal: button('nav-send-goal-btn'),
          sendCruise: button('nav-send-cruise-btn'),
          cancel: button('nav-cancel-btn'),
          clear: button('nav-clear-draft-btn'),
        },
      };
    })()""")


async def run(options):
    result = {
        'schema': 'ticket18-console-acceptance-v1',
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
        await wait_for(cdp, admin,
                       "(() => { const s = window.__robotConsole?.snapshot(); return !!(s && s.role === 'admin' && s.data && s.data.authenticated && !document.getElementById('console').hidden); })()",
                       25, 'admin console ready')
        await bring_to_front(cdp, admin)
        await wait_for(cdp, admin, "window.__robotConsole.snapshot().telemetry !== null", 15, 'admin telemetry')
        await wait_for(cdp, admin,
                       "(() => { const m = window.__robotConsole.snapshot().maps; return !!(m.global && m.global.imageReady && m.local && m.local.imageReady); })()",
                       20, 'admin maps decoded')

        step('create operator pairing code')
        await click(cdp, admin, 'create-operator-code')
        await wait_for(cdp, admin,
                       "/operator 配对码: [A-Z0-9]{4}-[A-Z0-9]{4}/.test(window.__robotConsole.snapshot().logs.join('\\n'))",
                       10, 'operator code')
        admin_logs = '\n'.join((await snapshot(cdp, admin))['logs'])
        operator_code = re.search(r'operator 配对码: ([A-Z0-9]{4}-[A-Z0-9]{4})', admin_logs).group(1)

        step('open operator tab and wait for idle nav state')
        operator = await open_target(cdp, 'operator', f"{options.base}/?code={operator_code}&debug=1")
        await bring_to_front(cdp, operator)
        await wait_for(cdp, operator,
                       "(() => { const s = window.__robotConsole?.snapshot(); return !!(s && s.role === 'operator' && s.data && s.data.authenticated && s.av && s.av.controlOpen && s.av.videoTrack && s.av.audioTrack); })()",
                       30, 'operator console ready')
        await wait_for(cdp, operator, "window.__robotConsole.snapshot().telemetry !== null", 15, 'operator telemetry')
        await wait_for(cdp, operator,
                       "(() => { const m = window.__robotConsole.snapshot().maps; return !!(m.global && m.global.imageReady && m.local && m.local.imageReady); })()",
                       20, 'operator maps decoded')
        await wait_for(cdp, operator,
                       "(() => { const s = window.__robotConsole.snapshot(); return !!(s.telemetry && s.telemetry.nav && s.telemetry.nav.state === 'idle' && s.control && s.control.nav_goal_state === 'idle'); })()",
                       20, 'operator nav idle')
        await wait_for(cdp, operator,
                       "(() => { const s = window.__robotConsole.snapshot(); return !!(s.caps && s.caps.canNavCommand && s.caps.canEditNav && !s.caps.canNavCancel); })()",
                       10, 'operator nav command capability')

        initial = await nav_ui(cdp, operator)
        check(initial['caps']['canEditNav'] is True, 'operator can edit nav draft', initial['caps'])
        check(initial['caps']['canNavCommand'] is True, 'operator can send nav goals in AUTO', initial['caps'])
        check(initial['caps']['canNavCancel'] is False, 'cancel disabled without an active goal', initial['caps'])
        check(initial['caps']['navCancelReason'] == '没有活动 Nav2 目标', 'cancel reason', initial['caps'])
        check(initial['buttons']['sendGoal']['disabled'] is True, 'send goal disabled with empty draft')
        check(initial['buttons']['sendCruise']['disabled'] is True, 'send cruise disabled with empty draft')
        check(initial['buttons']['cancel']['disabled'] is True, 'cancel disabled without active goal')
        check(initial['buttons']['sendGoal']['title'] == '先在地图上添加目标点', 'send goal empty-draft reason')
        check(initial['navDraftSummary'].startswith('草稿: 0 点'), 'draft summary empty', initial['navDraftSummary'])
        check(len(initial['navDraftItems']) == 0, 'draft list empty')
        check(initial['navCancelReasonText'] == '没有活动 Nav2 目标', 'cancel reason displayed', initial['navCancelReasonText'])
        check(initial['navCurrentText'] == '—', 'no current waypoint when idle', initial['navCurrentText'])
        check(initial['telemetryNav']['state'] == 'idle', 'telemetry nav idle', initial['telemetryNav'])
        result['steps']['initial_gating'] = initial

        operator_snap = await snapshot(cdp, operator)
        global_meta = operator_snap['maps']['global']
        local_meta = operator_snap['maps']['local']
        result['steps']['maps'] = {
            'global': {
                'version': global_meta['version'], 'width': global_meta['width'],
                'height': global_meta['height'], 'resolution': global_meta['resolution'],
                'originX': global_meta['originX'], 'originY': global_meta['originY'],
                'frameId': global_meta.get('frameId'), 'encoding': global_meta.get('encoding'),
            },
            'local': {
                'version': local_meta['version'], 'width': local_meta['width'],
                'height': local_meta['height'], 'resolution': local_meta['resolution'],
                'originX': local_meta['originX'], 'originY': local_meta['originY'],
                'frameId': local_meta.get('frameId'), 'encoding': local_meta.get('encoding'),
                'mapToOdom': local_meta['mapToOdom'],
            },
            'stats': operator_snap['maps']['stats'],
        }
        check(local_meta['mapToOdom']['valid'] is True, 'local map carries a valid map_to_odom', local_meta['mapToOdom'])
        check(abs(local_meta['mapToOdom']['x'] - 0.5) < 0.05 and
              abs(local_meta['mapToOdom']['y'] + 0.3) < 0.05 and
              abs(local_meta['mapToOdom']['yaw'] - 0.2) < 0.05,
              'map_to_odom comes from the non-identity static TF', local_meta['mapToOdom'])
        global_center = {
            'x': global_meta['originX'] + global_meta['width'] * global_meta['resolution'] / 2,
            'y': global_meta['originY'] + global_meta['height'] * global_meta['resolution'] / 2,
        }
        tolerance = 0.03

        step('reject a map click outside the map image')
        await click_canvas_local(cdp, operator, 'global-map', 3, 3)
        await wait_for(cdp, operator,
                       "/点击位置不在地图范围内/.test(window.__robotConsole.snapshot().logs.join('\\n'))",
                       5, 'outside-map click log')
        check((await snapshot(cdp, operator))['nav']['draft'] == [], 'outside click added no point')

        step('add two global-map points and edit the draft order')
        _, draft = await add_map_point(cdp, operator, 'global', global_center['x'], global_center['y'], 1)
        check(close_point(draft[0], global_center, tolerance), 'first global click maps to map centre',
              {'draft': draft[0], 'expected': global_center})
        target_second = {'x': global_center['x'] + 0.8, 'y': global_center['y'] + 0.5}
        _, draft = await add_map_point(cdp, operator, 'global', target_second['x'], target_second['y'], 2)
        check(close_point(draft[1], target_second, tolerance), 'second global click maps to map point',
              {'draft': draft[1], 'expected': target_second})
        await wait_for(cdp, operator, "document.querySelectorAll('#nav-draft-list li').length === 2",
                       5, 'draft list shows two items')
        await wait_for(cdp, operator,
                       "document.getElementById('nav-send-goal-btn').disabled === true && document.getElementById('nav-send-goal-btn').title.includes('恰好 1 个点') && document.getElementById('nav-send-cruise-btn').disabled === false",
                       5, 'two points enable cruise and disable single goal')
        list_dom = await nav_ui(cdp, operator)
        check(list_dom['navDraftItems'][0]['buttons'][0]['disabled'] is True, 'first item up button disabled')
        check(list_dom['navDraftItems'][1]['buttons'][1]['disabled'] is True, 'last item down button disabled')
        check(list_dom['buttons']['clear']['disabled'] is False, 'clear draft enabled with points')
        check('可发送巡航（2 点）' in list_dom['navReasonText'], 'cruise hint shown', list_dom['navReasonText'])
        first_label = list_dom['navDraftItems'][0]['text']
        await click_dom(cdp, operator, '#nav-draft-list li[data-index="0"] button[data-nav-action="down"]')
        await wait_for(cdp, operator,
                       f"(() => {{ const s = window.__robotConsole.snapshot(); const d = s.nav.draft[0]; return Math.abs(d.x - {target_second['x']}) < 0.05 && Math.abs(d.y - {target_second['y']}) < 0.05; }})()",
                       4, 'down reorders the first point')
        await wait_for(cdp, operator,
                       "document.querySelector('#nav-draft-list li[data-index=\"0\"] span')?.textContent.includes('#1')",
                       4, 'draft list reflects reordered point')
        await click_dom(cdp, operator, '#nav-draft-list li[data-index="1"] button[data-nav-action="up"]')
        await wait_for(cdp, operator,
                       f"(() => {{ const s = window.__robotConsole.snapshot(); const d = s.nav.draft[0]; return Math.abs(d.x - {global_center['x']}) < 0.05 && Math.abs(d.y - {global_center['y']}) < 0.05; }})()",
                       4, 'up restores the first point')
        await click_dom(cdp, operator, '#nav-draft-list li[data-index="0"] button[data-nav-action="remove"]')
        await wait_for(cdp, operator, "window.__robotConsole.snapshot().nav.draft.length === 1",
                       4, 'remove leaves one point')
        remaining = (await snapshot(cdp, operator))['nav']['draft'][0]
        check(close_point(remaining, target_second, tolerance), 'remaining point is the second one', remaining)
        await click_dom(cdp, operator, '#nav-clear-draft-btn')
        await wait_for(cdp, operator, "window.__robotConsole.snapshot().nav.draft.length === 0",
                       4, 'clear empties the draft')
        await wait_for(cdp, operator, "document.getElementById('nav-draft-list').children.length === 0",
                       4, 'draft list cleared')
        result['steps']['draft_edit'] = {
            'first_label': first_label, 'global_center': global_center,
            'second_target': target_second, 'remaining_after_reorder_remove': remaining,
        }

        step('click local costmap and verify map_to_odom conversion')
        local_snap = (await snapshot(cdp, operator))['maps']['local']
        transform = local_snap['mapToOdom']
        odom_target = {
            'x': local_snap['originX'] + local_snap['width'] * local_snap['resolution'] * 0.7,
            'y': local_snap['originY'] + local_snap['height'] * local_snap['resolution'] * 0.65,
        }
        expected_map = odom_to_map(odom_target, transform)
        _, local_draft = await add_map_point(cdp, operator, 'local', odom_target['x'], odom_target['y'], 1)
        check(close_point(local_draft[0], expected_map, 0.05), 'local click is converted through map_to_odom',
              {'draft': local_draft[0], 'expected': expected_map, 'odom_target': odom_target, 'transform': transform})
        await wait_for(cdp, operator,
                       "/局部代价地图经 map_to_odom 换算/.test(window.__robotConsole.snapshot().logs.join('\\n'))",
                       4, 'local conversion log')
        check('map_to_odom' in (await nav_ui(cdp, operator))['navEditReasonText'], 'map_to_odom hint displayed')
        await click_dom(cdp, operator, '#nav-clear-draft-btn')
        await wait_for(cdp, operator, "window.__robotConsole.snapshot().nav.draft.length === 0", 4, 'draft cleared after local test')
        result['steps']['local_click'] = {
            'odom_target': odom_target, 'map_to_odom': transform,
            'expected_map': expected_map, 'draft': local_draft[0],
        }

        step('gate draft sending while authority is REMOTE and pair a rejection')
        await add_map_point(cdp, operator, 'global', global_center['x'], global_center['y'], 1)
        await click(cdp, operator, 'takeover-btn')
        await wait_for(cdp, operator,
                       "(() => { const s = window.__robotConsole.snapshot(); return !!(s.control.authority_mode === 'REMOTE' && s.caps && s.caps.canSendMotion); })()",
                       10, 'operator takes control in REMOTE')
        remote_ui = await nav_ui(cdp, operator)
        check(remote_ui['caps']['canNavCommand'] is False, 'nav command disabled in REMOTE', remote_ui['caps'])
        check(remote_ui['caps']['canEditNav'] is False, 'nav draft editing disabled in REMOTE', remote_ui['caps'])
        check('仅在 AUTO' in remote_ui['caps']['editNavReason'], 'REMOTE edit reason', remote_ui['caps'])
        check('仅在 AUTO' in remote_ui['navEditReasonText'], 'REMOTE edit reason visible', remote_ui['navEditReasonText'])
        check(remote_ui['caps']['navReason'] == '仅在 AUTO 且未接管时可下发目标点', 'REMOTE nav reason', remote_ui['caps'])
        check(remote_ui['buttons']['sendGoal']['disabled'] is True and
              '仅在 AUTO' in remote_ui['buttons']['sendGoal']['title'], 'send goal disabled in REMOTE', remote_ui['buttons']['sendGoal'])
        check(remote_ui['buttons']['sendCruise']['disabled'] is True, 'send cruise disabled in REMOTE')
        check(remote_ui['buttons']['cancel']['disabled'] is True and
              '仅在 AUTO' in remote_ui['buttons']['cancel']['title'], 'cancel disabled in REMOTE', remote_ui['buttons']['cancel'])
        check('仅在 AUTO' in remote_ui['navReasonText'], 'REMOTE reason visible', remote_ui['navReasonText'])
        rejected = await evaluate(cdp, operator,
            "window.__robotConsole.rawRequest('nav_goal_request', { frame_id: 'map', poses: [{ x: 0.8, y: 0.5 }] })"
            ".then((r) => ({ type: r.type, accepted: r.accepted, reason: r.reason, detail: r.detail }))")
        check(rejected['type'] == 'nav_goal_result' and rejected['accepted'] is False and
              rejected['reason'] == 'invalid_state', 'Data node pairs nav_goal_result rejection', rejected)
        await wait_for(cdp, operator,
                       "(() => { const s = window.__robotConsole.snapshot(); return !!(s.nav.lastResult && s.nav.lastResult.type === 'nav_goal_result' && s.nav.lastResult.accepted === false && s.nav.lastResult.reason === 'invalid_state'); })()",
                       5, 'nav rejection stored')
        await wait_for(cdp, operator,
                       "/目标点被拒绝: 当前状态不允许/.test(document.getElementById('nav-failure').textContent)",
                       5, 'nav rejection failure reason shown')
        await click(cdp, operator, 'release-btn')
        await wait_for(cdp, operator,
                       "(() => { const s = window.__robotConsole.snapshot(); return !!(s.control.authority_mode === 'AUTO' && s.caps && s.caps.canNavCommand && !document.getElementById('nav-send-goal-btn').disabled); })()",
                       10, 'released back to AUTO with one draft point')
        result['steps']['remote_rejection'] = {
            'ui': remote_ui, 'server_reply': rejected,
            'log_tail': (await snapshot(cdp, operator))['logs'][-3:],
        }

        step('send a single goal and verify accept pairing and telemetry echo')
        await click(cdp, operator, 'nav-send-goal-btn')
        await wait_for(cdp, operator,
                       "(() => { const s = window.__robotConsole.snapshot(); return !!(s.nav.lastResult && s.nav.lastResult.type === 'nav_goal_result' && s.nav.lastResult.accepted && s.nav.lastResult.activeGoalId); })()",
                       10, 'single nav_goal_result accepted')
        await wait_for(cdp, operator,
                       "(() => { const n = window.__robotConsole.snapshot().telemetry?.nav || {}; return !!(n.source === 'web' && Array.isArray(n.waypoints) && n.waypoints.length === 1 && (n.state === 'accepted' || n.state === 'executing')); })()",
                       10, 'single goal echoed in telemetry nav')
        await wait_for(cdp, operator,
                       "(() => { const s = window.__robotConsole.snapshot(); return !!(s.caps.canNavCommand === false && s.caps.canNavCancel === true && s.nav.draft.length === 0); })()",
                       10, 'active goal gates send and enables cancel')
        await wait_for(cdp, operator,
                       "document.getElementById('nav-send-goal-btn').disabled === true && document.getElementById('nav-send-goal-btn').title.includes('已有活动 Nav2 目标') && document.getElementById('nav-cancel-btn').disabled === false",
                       5, 'single goal DOM gating')
        single = await nav_ui(cdp, operator)
        goal_id = single['nav']['lastResult']['activeGoalId']
        check(goal_id and goal_id in single['navGoalText'] and 'source web' in single['navGoalText'],
              'nav goal echo shows goal id and source web', single['navGoalText'])
        check('waypoints 1' in single['navRouteText'], 'nav route shows one waypoint', single['navRouteText'])
        check(single['navCurrentText'].startswith('#1/1 '), 'current waypoint is #1/1', single['navCurrentText'])
        check(single['navStateText'] == single['telemetryNav']['state'], 'nav state matches telemetry', single)
        check('目标点已接受' in single['navResultText'] and '1 点' in single['navResultText'],
              'single goal accepted result shown with waypoint count', single['navResultText'])
        check(single['navFailureText'] == '—', 'no failure text for accepted executing goal', single['navFailureText'])
        check(single['buttons']['cancel']['disabled'] is False, 'cancel button enabled for active goal')
        result['steps']['single_goal'] = {
            'last_result': single['nav']['lastResult'],
            'telemetry_nav': single['telemetryNav'],
            'goal_text': single['navGoalText'], 'route_text': single['navRouteText'],
            'current_text': single['navCurrentText'], 'state_text': single['navStateText'],
            'result_text': single['navResultText'],
        }

        step('cancel the single goal and verify cancel pairing')
        await click(cdp, operator, 'nav-cancel-btn')
        await wait_for(cdp, operator,
                       "(() => { const s = window.__robotConsole.snapshot(); return !!(s.nav.lastResult && s.nav.lastResult.type === 'nav_cancel_result' && s.nav.lastResult.accepted); })()",
                       10, 'single nav_cancel_result accepted')
        await wait_for(cdp, operator,
                       "(() => { const s = window.__robotConsole.snapshot(); return !!(s.telemetry?.nav?.state === 'canceled' && s.control.nav_goal_state === 'idle' && s.caps.canNavCommand === true && s.caps.canNavCancel === false); })()",
                       15, 'single goal canceled and nav idle')
        await wait_for(cdp, operator,
                       "document.getElementById('nav-failure').textContent.includes('导航已取消') && document.getElementById('nav-cancel-btn').disabled === true && document.getElementById('nav-cancel-btn').title === '没有活动 Nav2 目标' && document.getElementById('nav-edit-reason').textContent.includes('点击')",
                       5, 'cancel terminal UI')
        after_cancel = await nav_ui(cdp, operator)
        check('取消已接受' in after_cancel['navResultText'], 'cancel accepted result shown', after_cancel['navResultText'])
        check(after_cancel['buttons']['sendGoal']['disabled'] is True and
              after_cancel['buttons']['sendGoal']['title'] == '先在地图上添加目标点',
              'empty draft after accepted goal', after_cancel['buttons']['sendGoal'])
        result['steps']['single_cancel'] = {
            'last_result': after_cancel['nav']['lastResult'],
            'telemetry_nav': after_cancel['telemetryNav'],
            'failure_text': after_cancel['navFailureText'], 'result_text': after_cancel['navResultText'],
            'cancel_button': after_cancel['buttons']['cancel'],
        }

        step('send a three-point cruise, verify index echo, busy reject and cancel')
        cruise_targets = [
            {'x': global_center['x'] + 0.4, 'y': global_center['y'] + 0.2},
            {'x': global_center['x'] + 0.9, 'y': global_center['y'] + 0.4},
            {'x': global_center['x'] + 1.2, 'y': global_center['y'] + 0.7},
        ]
        for index, target in enumerate(cruise_targets):
            _, draft = await add_map_point(cdp, operator, 'global', target['x'], target['y'], index + 1)
            check(close_point(draft[index], target, tolerance), 'cruise point placed in order',
                  {'index': index, 'draft': draft[index], 'expected': target})
        await wait_for(cdp, operator,
                       "document.getElementById('nav-send-cruise-btn').disabled === false && document.getElementById('nav-send-goal-btn').disabled === true",
                       5, 'three points enable cruise send')
        await click(cdp, operator, 'nav-send-cruise-btn')
        await wait_for(cdp, operator,
                       "(() => { const r = window.__robotConsole.snapshot().nav.lastResult; return !!(r && r.type === 'nav_goal_result' && r.accepted && r.waypointCount === 3 && r.activeGoalId); })()",
                       10, 'cruise nav_goal_result accepted')
        await wait_for(cdp, operator,
                       "(() => { const s = window.__robotConsole.snapshot(); const n = s.telemetry?.nav || {}; return !!(n.source === 'web' && Array.isArray(n.waypoints) && n.waypoints.length === 3 && n.current_index >= 1); })()",
                       15, 'cruise echoed and feedback advances current_index')
        await wait_for(cdp, operator,
                       "document.getElementById('nav-current-waypoint').textContent.startsWith('#2/3 ') && document.getElementById('nav-route').textContent.includes('waypoints 3') && document.getElementById('nav-route').textContent.includes('current_index 1')",
                       5, 'cruise current waypoint UI')
        cruise = await nav_ui(cdp, operator)
        cruise_goal_id = cruise['nav']['lastResult']['activeGoalId']
        check(cruise_goal_id in cruise['navGoalText'] and 'source web' in cruise['navGoalText'],
              'cruise goal echo', cruise['navGoalText'])
        check('waypoints 3' in cruise['navRouteText'], 'cruise route has three waypoints', cruise['navRouteText'])
        check('3 点' in cruise['navResultText'], 'cruise result has waypoint count', cruise['navResultText'])
        check(cruise['caps']['canEditNav'] is False, 'cruise active goal blocks draft editing', cruise['caps'])
        check(cruise['buttons']['cancel']['disabled'] is False, 'cancel enabled during cruise')
        busy_reply = await evaluate(cdp, operator,
            "window.__robotConsole.rawRequest('nav_goal_request', { frame_id: 'map', poses: [{ x: 0.9, y: 0.2 }] })"
            ".then((r) => ({ type: r.type, accepted: r.accepted, reason: r.reason, detail: r.detail }))")
        check(busy_reply['type'] == 'nav_goal_result' and busy_reply['accepted'] is False and
              busy_reply['reason'] == 'busy', 'Data node pairs busy nav_goal_result rejection', busy_reply)
        await wait_for(cdp, operator,
                       "/目标点被拒绝: 忙/.test(document.getElementById('nav-failure').textContent)",
                       5, 'busy failure reason shown')
        await click(cdp, operator, 'nav-cancel-btn')
        await wait_for(cdp, operator,
                       "(() => { const s = window.__robotConsole.snapshot(); return !!(s.nav.lastResult && s.nav.lastResult.type === 'nav_cancel_result' && s.nav.lastResult.accepted); })()",
                       10, 'cruise nav_cancel_result accepted')
        await wait_for(cdp, operator,
                       "(() => { const s = window.__robotConsole.snapshot(); return !!(s.telemetry?.nav?.state === 'canceled' && s.control.nav_goal_state === 'idle' && s.caps.canNavCommand === true); })()",
                       15, 'cruise canceled and nav idle')
        await wait_for(cdp, operator,
                       "document.getElementById('nav-failure').textContent.includes('导航已取消')",
                       5, 'cruise cancel terminal UI')
        result['steps']['cruise'] = {
            'targets': cruise_targets, 'last_result_before_busy': cruise['nav']['lastResult'],
            'telemetry_nav': cruise['telemetryNav'], 'busy_reply': busy_reply,
            'goal_text': cruise['navGoalText'], 'route_text': cruise['navRouteText'],
            'current_text': cruise['navCurrentText'], 'result_text': cruise['navResultText'],
            'after_cancel': (await nav_ui(cdp, operator))['nav']['lastResult'],
        }

        step('latch E-stop and verify nav controls are disabled with the reason')
        await click(cdp, operator, 'estop-btn')
        await wait_for(cdp, operator,
                       "(() => { const s = window.__robotConsole.snapshot(); return !!(s.control.estop_latched && s.caps && !s.caps.canNavCommand && s.caps.navReason.includes('E-stop 已锁存')); })()",
                       10, 'E-stop latched and nav gated')
        await wait_for(cdp, operator,
                       "document.getElementById('nav-reason').textContent.includes('E-stop 已锁存') && document.getElementById('nav-send-goal-btn').disabled === true && document.getElementById('nav-send-goal-btn').title.includes('E-stop 已锁存') && document.getElementById('nav-send-cruise-btn').disabled === true && document.getElementById('nav-cancel-btn').disabled === true",
                       5, 'E-stop nav gating UI')
        estop = await nav_ui(cdp, operator)
        check('E-stop 已锁存' in estop['navReasonText'], 'E-stop reason visible', estop['navReasonText'])
        check('E-stop 已锁存' in estop['navCancelReasonText'], 'E-stop cancel reason visible', estop['navCancelReasonText'])
        check(estop['buttons']['sendGoal']['disabled'] is True and
              estop['buttons']['sendCruise']['disabled'] is True and
              estop['buttons']['cancel']['disabled'] is True, 'all nav action buttons disabled under E-stop')
        check(estop['caps']['canEditNav'] is False, 'nav draft editing disabled under E-stop', estop['caps'])
        check('E-stop' in estop['caps']['editNavReason'], 'E-stop edit reason', estop['caps'])
        result['steps']['estop_gating'] = {
            'caps': estop['caps'], 'nav_reason': estop['navReasonText'],
            'nav_cancel_reason': estop['navCancelReasonText'], 'buttons': estop['buttons'],
            'control': estop['control'],
        }

        step('admin changes operator role to viewer and viewer is read-only')
        await bring_to_front(cdp, admin)
        await evaluate(cdp, admin, "document.getElementById('admin-refresh').click(); true")
        operator_short = (await snapshot(cdp, operator))['sessionId'][:8]
        await wait_for(cdp, admin,
                       f"document.getElementById('admin-sessions').textContent.includes({json.dumps(operator_short)})",
                       10, 'operator row in admin sessions')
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
        await wait_for(cdp, operator,
                       "document.querySelector('.nav-editor').hidden === true",
                       5, 'viewer nav editor hidden')
        viewer = await nav_ui(cdp, operator)
        check(viewer['caps']['canEditNav'] is False, 'viewer cannot edit nav', viewer['caps'])
        check(viewer['caps']['editNavReason'] == '当前角色只读', 'viewer edit reason', viewer['caps'])
        await click_canvas_world(cdp, operator, 'global', global_center['x'], global_center['y'])
        await wait_for(cdp, operator,
                       "/无法添加目标点: 当前角色只读/.test(window.__robotConsole.snapshot().logs.join('\\n'))",
                       5, 'viewer map click rejected with reason')
        check((await snapshot(cdp, operator))['nav']['draft'] == [], 'viewer map click added no point')
        viewer_rejected = await evaluate(cdp, operator,
            "window.__robotConsole.rawRequest('nav_goal_request', { frame_id: 'map', poses: [{ x: 0, y: 0 }] })"
            ".then((r) => ({ type: r.type, accepted: r.accepted, reason: r.reason }))")
        check(viewer_rejected['type'] == 'nav_goal_result' and viewer_rejected['accepted'] is False and
              viewer_rejected['reason'] == 'forbidden', 'Data node rejects viewer nav goal', viewer_rejected)
        await wait_for(cdp, operator,
                       "/目标点被拒绝: 当前角色(只读|无权限)/.test(document.getElementById('nav-failure').textContent)",
                       5, 'viewer rejection reason visible in read-only nav panel')
        result['steps']['role_revocation'] = {
            'ui': viewer, 'map_click_draft': (await snapshot(cdp, operator))['nav']['draft'],
            'server_reply': viewer_rejected,
            'nav_failure_text': (await nav_ui(cdp, operator))['navFailureText'],
        }

        step('admin kicks operator session')
        await bring_to_front(cdp, admin)
        await evaluate(cdp, admin, "document.getElementById('admin-refresh').click(); true")
        await wait_for(cdp, admin,
                       f"document.getElementById('admin-sessions').textContent.includes({json.dumps(operator_short)})",
                       10, 'operator row before kick')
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
        await wait_for(cdp, operator,
                       "document.getElementById('login').hidden === false && document.getElementById('console').hidden === true",
                       8, 'operator kicked to login')
        login_status = await evaluate(cdp, operator, "document.getElementById('login-status').textContent")
        check('kicked' in login_status or '权限' in login_status, 'kick reason shown', login_status)
        result['steps']['session_kick'] = {'login_status': login_status}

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
    parser.add_argument('--out', default='/tmp/t18-console-acceptance.json')
    options = parser.parse_args()
    result = asyncio.run(run(options))
    with open(options.out, 'w', encoding='utf-8') as handle:
        json.dump(result, handle, ensure_ascii=False, indent=2)
        handle.write('\n')
    summary = {
        'ok': result.get('ok'),
        'error': result.get('error'),
        'out': options.out,
        'console_errors_total': result.get('console_errors_total'),
        'steps': list(result.get('steps', {}).keys()),
    }
    print(json.dumps(summary, ensure_ascii=False))
    return 0 if result.get('ok') else 1


if __name__ == '__main__':
    sys.exit(main())
