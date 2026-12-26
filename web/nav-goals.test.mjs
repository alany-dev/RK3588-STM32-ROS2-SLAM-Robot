import { test } from 'node:test';
import assert from 'node:assert/strict';
import { computeMapViewport, odomToMapPoint, worldToCanvas } from './map-renderer.js';
import {
  NAV_MAX_WAYPOINTS, addNavDraftPoint, clearNavDraft, describeNavDraft,
  describeNavFailure, describeNavPoint, describeNavReason, describeNavResult,
  hasActiveNavGoal, makeNavResult, mapClickToNavPoint, moveNavDraftPoint,
  navDraftActionGating, removeNavDraftPoint,
} from './nav-goals.js';

const GLOBAL = {
  kind: 'global', frameId: 'map', width: 100, height: 80, resolution: 0.1,
  originX: -5, originY: -4, encoding: 'png',
};

const LOCAL = {
  kind: 'local', frameId: 'odom', width: 4, height: 4, resolution: 0.05,
  originX: -0.1, originY: -0.1, encoding: 'raw_u8',
};

test('global map clicks convert to map-frame points and reject outside clicks', () => {
  const viewport = computeMapViewport(GLOBAL, 420, 220);
  const centerCanvas = worldToCanvas(viewport, 0, 0);
  const center = mapClickToNavPoint({
    kind: 'global', canvasX: centerCanvas.x, canvasY: centerCanvas.y,
    canvasWidth: 420, canvasHeight: 220, snapshot: GLOBAL,
  });
  assert.equal(center.ok, true);
  assert.ok(Math.abs(center.point.x) < 1e-9);
  assert.ok(Math.abs(center.point.y) < 1e-9);
  const cornerCanvas = worldToCanvas(viewport, -5, -4);
  const corner = mapClickToNavPoint({
    kind: 'global', canvasX: cornerCanvas.x, canvasY: cornerCanvas.y,
    canvasWidth: 420, canvasHeight: 220, snapshot: GLOBAL,
  });
  assert.ok(Math.abs(corner.point.x + 5) < 1e-9);
  assert.ok(Math.abs(corner.point.y + 4) < 1e-9);
  const outside = mapClickToNavPoint({
    kind: 'global', canvasX: 20, canvasY: 20, canvasWidth: 420, canvasHeight: 220,
    snapshot: GLOBAL,
  });
  assert.equal(outside.ok, false);
  assert.equal(outside.reason, 'outside_map');
  assert.equal(mapClickToNavPoint({
    kind: 'global', canvasX: 10, canvasY: 10, canvasWidth: 420, canvasHeight: 220,
    snapshot: null,
  }).reason, 'no_map');
});

test('local costmap clicks are converted with map_to_odom and require it', () => {
  const mapToOdom = { x: 1, y: 2, yaw: 0.5, valid: true };
  const result = mapClickToNavPoint({
    kind: 'local', canvasX: 110, canvasY: 110, canvasWidth: 220, canvasHeight: 220,
    snapshot: LOCAL, mapToOdom,
  });
  assert.equal(result.ok, true);
  const expected = odomToMapPoint({ x: 0, y: 0 }, mapToOdom);
  assert.ok(Math.abs(result.point.x - expected.x) < 1e-9);
  assert.ok(Math.abs(result.point.y - expected.y) < 1e-9);
  const noTransform = mapClickToNavPoint({
    kind: 'local', canvasX: 110, canvasY: 110, canvasWidth: 220, canvasHeight: 220,
    snapshot: LOCAL, mapToOdom: { x: 0, y: 0, yaw: 0, valid: false },
  });
  assert.equal(noTransform.ok, false);
  assert.equal(noTransform.reason, 'map_to_odom_unavailable');
  assert.equal(mapClickToNavPoint({
    kind: 'local', canvasX: 110, canvasY: 110, canvasWidth: 220, canvasHeight: 220,
    snapshot: { ...LOCAL, frameId: 'map' }, mapToOdom,
  }).reason, 'unsupported_frame');
});

test('draft points support add, remove, reorder, clear and the 64-point limit', () => {
  let draft = [];
  let result = addNavDraftPoint(draft, { x: 1, y: 2 });
  assert.equal(result.ok, true);
  draft = result.draft;
  draft = addNavDraftPoint(draft, { x: 3, y: 4 }).draft;
  assert.deepEqual(draft, [{ x: 1, y: 2 }, { x: 3, y: 4 }]);
  assert.equal(addNavDraftPoint(draft, { x: NaN, y: 1 }).reason, 'invalid_point');
  assert.equal(addNavDraftPoint(draft, null).reason, 'invalid_point');
  assert.deepEqual(moveNavDraftPoint(draft, 0, 1).draft, [{ x: 3, y: 4 }, { x: 1, y: 2 }]);
  assert.equal(moveNavDraftPoint(draft, 0, -1).reason, 'invalid_index');
  assert.equal(moveNavDraftPoint(draft, 5, 1).reason, 'invalid_index');
  assert.deepEqual(removeNavDraftPoint(draft, 0).draft, [{ x: 3, y: 4 }]);
  assert.equal(removeNavDraftPoint(draft, 9).reason, 'invalid_index');
  assert.deepEqual(clearNavDraft(), []);
  let large = [];
  for (let index = 0; index < NAV_MAX_WAYPOINTS; index += 1) {
    const added = addNavDraftPoint(large, { x: index, y: 0 });
    assert.equal(added.ok, true);
    large = added.draft;
  }
  const over = addNavDraftPoint(large, { x: 999, y: 999 });
  assert.equal(over.ok, false);
  assert.equal(over.reason, 'max_waypoints');
  assert.equal(over.draft.length, NAV_MAX_WAYPOINTS);
  assert.match(describeNavDraft(large), /已达 64 点上限/);
  assert.match(describeNavDraft([]), /点击地图添加/);
  assert.match(describeNavDraft([{ x: 0, y: 0 }]), /单目标/);
  assert.match(describeNavDraft([{ x: 0, y: 0 }, { x: 1, y: 1 }]), /巡航/);
  assert.equal(describeNavPoint({ x: 1.234, y: -2 }, 0), '#1 (1.23, -2.00)');
});

const GOOD_CAPS = {
  canNavCommand: true, navReason: '', canNavCancel: true, navCancelReason: '',
  canEditNav: true, editNavReason: '',
};

test('send/cancel gating reflects role, state, active goal, waypoint count and busy', () => {
  const empty = navDraftActionGating({ caps: GOOD_CAPS, draftLength: 0 });
  assert.equal(empty.canSendGoal, false);
  assert.equal(empty.sendGoalReason, '先在地图上添加目标点');
  assert.equal(empty.canSendCruise, false);
  assert.equal(empty.sendCruiseReason, '发送巡航需要至少 2 个点');
  assert.equal(empty.canEdit, true);
  const one = navDraftActionGating({ caps: GOOD_CAPS, draftLength: 1 });
  assert.equal(one.canSendGoal, true);
  assert.equal(one.canSendCruise, false);
  const two = navDraftActionGating({ caps: GOOD_CAPS, draftLength: 2 });
  assert.equal(two.canSendGoal, false);
  assert.match(two.sendGoalReason, /恰好 1 个点/);
  assert.equal(two.canSendCruise, true);
  const max = navDraftActionGating({ caps: GOOD_CAPS, draftLength: NAV_MAX_WAYPOINTS });
  assert.equal(max.canSendCruise, true);
  const over = navDraftActionGating({ caps: GOOD_CAPS, draftLength: NAV_MAX_WAYPOINTS + 1 });
  assert.equal(over.canSendCruise, false);
  assert.match(over.sendCruiseReason, /最多 64 个点/);
  const viewer = navDraftActionGating({
    caps: { canNavCommand: false, navReason: '当前角色只读', canNavCancel: false,
      navCancelReason: '当前角色只读', canEditNav: false, editNavReason: '当前角色只读' },
    draftLength: 1,
  });
  assert.equal(viewer.canSendGoal, false);
  assert.equal(viewer.sendGoalReason, '当前角色只读');
  assert.equal(viewer.canCancel, false);
  assert.equal(viewer.cancelReason, '当前角色只读');
  assert.equal(viewer.canEdit, false);
  assert.equal(viewer.editReason, '当前角色只读');
  const remote = navDraftActionGating({
    caps: { ...GOOD_CAPS, canNavCommand: false,
      navReason: '仅在 AUTO 且未接管时可下发目标点', canNavCancel: false,
      navCancelReason: '仅在 AUTO 且未接管时可取消导航' },
    draftLength: 1, busy: true,
  });
  assert.equal(remote.canSendGoal, false);
  assert.equal(remote.sendGoalReason, '请求中…');
  assert.equal(remote.canEdit, false);
  assert.equal(remote.editReason, '请求中…');
  const idle = navDraftActionGating({
    caps: { ...GOOD_CAPS, canNavCommand: false,
      navReason: '已有活动 Nav2 目标', canNavCancel: false,
      navCancelReason: '没有活动 Nav2 目标' },
    draftLength: 1,
  });
  assert.equal(idle.sendGoalReason, '已有活动 Nav2 目标');
  assert.equal(idle.cancelReason, '没有活动 Nav2 目标');
  assert.equal(navDraftActionGating({ caps: GOOD_CAPS, draftLength: 0 }).canCancel, true);
});

test('active nav detection combines telemetry nav state and control nav_goal_state', () => {
  for (const state of ['accepted', 'executing', 'canceling', 'active']) {
    assert.equal(hasActiveNavGoal({ telemetry: { nav: { state } } }), true, state);
  }
  for (const state of ['idle', 'succeeded', 'canceled', 'aborted', '', 'unknown']) {
    assert.equal(hasActiveNavGoal({ telemetry: { nav: { state } } }), false, state);
  }
  assert.equal(hasActiveNavGoal({ control: { nav_goal_state: 'active' } }), true);
  assert.equal(hasActiveNavGoal({ control: { nav_goal_state: 'canceling' } }), true);
  assert.equal(hasActiveNavGoal({ control: { nav_goal_state: 'idle' } }), false);
  assert.equal(hasActiveNavGoal({}), false);
});

test('Nav2 state, failure, result and reason text are explicit', () => {
  assert.deepEqual(makeNavResult(), {
    type: 'nav_goal_result', accepted: false, reason: '', detail: '',
    navState: '', activeGoalId: '', waypointCount: 0,
  });
  assert.equal(makeNavResult({ type: 'nav_cancel_result', reason: 'busy' }).reason, 'busy');
  assert.equal(describeNavFailure({ telemetry: { nav: { state: 'aborted' } } }),
    'Nav2 目标失败 (aborted)');
  assert.equal(describeNavFailure({ telemetry: { nav: { state: 'canceled' } } }),
    '导航已取消');
  assert.equal(describeNavFailure({
    lastResult: { type: 'nav_goal_result', accepted: false, reason: 'busy', detail: 'a Nav2 goal is already active' },
  }), '目标点被拒绝: 忙（已有控制端或接管进行中） (a Nav2 goal is already active)');
  assert.equal(describeNavFailure({ telemetry: { nav: { state: 'executing' } } }), '');
  assert.equal(describeNavResult(null), '—');
  assert.equal(describeNavResult({
    type: 'nav_goal_result', accepted: true, activeGoalId: 'abc', navState: 'accepted', waypointCount: 3,
  }), '目标点已接受 · goal abc · Nav2 accepted · 3 点');
  assert.equal(describeNavResult({
    type: 'nav_cancel_result', accepted: true, activeGoalId: 'abc', navState: 'canceling', waypointCount: 0,
  }), '取消已接受 · goal abc · Nav2 canceling');
  assert.match(describeNavResult({
    type: 'nav_cancel_result', accepted: false, reason: 'invalid_state', detail: 'no active Nav2 goal',
  }), /取消被拒绝: 当前状态不允许 \(no active Nav2 goal\)/);
  assert.equal(describeNavReason('map_to_odom_unavailable'),
    '局部代价地图缺少有效 map_to_odom，无法换算到 map');
  assert.equal(describeNavReason('outside_map'), '点击位置不在地图范围内');
  assert.equal(describeNavReason('forbidden'), '当前角色只读');
});
