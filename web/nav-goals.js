// Navigation target/cruise point drafting, map-click conversion and Nav2
// action gating (ticket 18).  Draft points are always stored in the map frame;
// clicks on the local costmap are converted with the snapshot's map_to_odom.

import { describeReason, formatNumber } from './console-model.js';
import {
  canvasToWorld, computeMapViewport, mapImageCanvasRect, odomToMapPoint,
} from './map-renderer.js';

export const NAV_MAX_WAYPOINTS = 64;

const ACTIVE_NAV_STATES = new Set(['accepted', 'executing', 'canceling', 'active']);
const NAV_STATE_LABELS = {
  idle: '空闲',
  accepted: '已接受',
  executing: '执行中',
  canceling: '取消中',
  succeeded: '成功',
  canceled: '已取消',
  aborted: '失败',
  unknown: '未知',
};

function validPoint(point) {
  if (!point || typeof point !== 'object') return null;
  const x = Number(point.x);
  const y = Number(point.y);
  if (!Number.isFinite(x) || !Number.isFinite(y)) return null;
  return { x, y };
}

export function hasActiveNavGoal({ telemetry = null, control = null } = {}) {
  const state = String(telemetry?.nav?.state || '').toLowerCase();
  if (ACTIVE_NAV_STATES.has(state)) return true;
  const controlState = String(control?.nav_goal_state || '').toLowerCase();
  return controlState === 'active' || controlState === 'canceling';
}

export function navStateLabel(state) {
  if (!state) return '—';
  const key = String(state).toLowerCase();
  const label = NAV_STATE_LABELS[key];
  return label ? `${state}（${label}）` : String(state);
}

// Converts a canvas click to a map-frame point.  The global map is already in
// the map frame; the local costmap is in odom and is transformed through the
// `map_to_odom` transform carried by its snapshot (map <- odom).
export function mapClickToNavPoint({
  kind = 'global', canvasX, canvasY, canvasWidth, canvasHeight,
  snapshot = null, mapToOdom = null,
}) {
  if (!snapshot) return { ok: false, reason: 'no_map' };
  if (!(canvasWidth > 0) || !(canvasHeight > 0)) {
    return { ok: false, reason: 'invalid_canvas' };
  }
  const x = Number(canvasX);
  const y = Number(canvasY);
  if (!Number.isFinite(x) || !Number.isFinite(y)) {
    return { ok: false, reason: 'invalid_click' };
  }
  const expectedFrame = kind === 'local' ? 'odom' : 'map';
  if ((snapshot.frameId || expectedFrame) !== expectedFrame) {
    return { ok: false, reason: 'unsupported_frame' };
  }
  const viewport = computeMapViewport(snapshot, canvasWidth, canvasHeight);
  if (viewport.empty) return { ok: false, reason: 'no_map' };
  const rect = mapImageCanvasRect(viewport);
  if (x < rect.x || x > rect.x + rect.width ||
    y < rect.y || y > rect.y + rect.height) {
    return { ok: false, reason: 'outside_map' };
  }
  const world = canvasToWorld(viewport, x, y);
  if (!Number.isFinite(world.x) || !Number.isFinite(world.y)) {
    return { ok: false, reason: 'invalid_point' };
  }
  if (kind === 'local') {
    if (!mapToOdom || !mapToOdom.valid) {
      return { ok: false, reason: 'map_to_odom_unavailable' };
    }
    const converted = odomToMapPoint(world, mapToOdom);
    if (!converted) return { ok: false, reason: 'map_to_odom_unavailable' };
    return { ok: true, reason: '', point: { x: converted.x, y: converted.y } };
  }
  return { ok: true, reason: '', point: { x: world.x, y: world.y } };
}

export function addNavDraftPoint(draft, point) {
  const list = Array.isArray(draft) ? draft : [];
  const valid = validPoint(point);
  if (!valid) return { ok: false, reason: 'invalid_point', draft: list };
  if (list.length >= NAV_MAX_WAYPOINTS) {
    return { ok: false, reason: 'max_waypoints', draft: list };
  }
  return { ok: true, reason: '', draft: [...list.map((item) => ({ x: item.x, y: item.y })), valid] };
}

export function removeNavDraftPoint(draft, index) {
  const list = Array.isArray(draft) ? draft : [];
  if (!Number.isInteger(index) || index < 0 || index >= list.length) {
    return { ok: false, reason: 'invalid_index', draft: list };
  }
  return { ok: true, reason: '', draft: list.filter((_, item) => item !== index) };
}

export function moveNavDraftPoint(draft, index, delta) {
  const list = Array.isArray(draft) ? draft : [];
  const target = index + delta;
  if (!Number.isInteger(index) || !Number.isInteger(delta) ||
    index < 0 || index >= list.length || target < 0 || target >= list.length) {
    return { ok: false, reason: 'invalid_index', draft: list };
  }
  const next = list.slice();
  const [item] = next.splice(index, 1);
  next.splice(target, 0, item);
  return { ok: true, reason: '', draft: next };
}

export function clearNavDraft() {
  return [];
}

// Sending needs role + data + AUTO + cleared E-stop + armed + no active goal
// (caps.canNavCommand); single vs cruise adds the waypoint-count requirement.
// Cancel needs the same base gates plus an actually active goal.
export function navDraftActionGating({ caps = null, draftLength = 0, busy = false } = {}) {
  const length = Number.isInteger(draftLength) ? draftLength : 0;
  const busyReason = busy ? '请求中…' : '';
  let sendGoalReason = '';
  if (busyReason) sendGoalReason = busyReason;
  else if (!caps?.canNavCommand) sendGoalReason = caps?.navReason || '当前不可发送导航目标';
  else if (length === 0) sendGoalReason = '先在地图上添加目标点';
  else if (length > NAV_MAX_WAYPOINTS) sendGoalReason = `最多 ${NAV_MAX_WAYPOINTS} 个点`;
  else if (length !== 1) sendGoalReason = '发送目标点需要恰好 1 个点；2 点及以上请用发送巡航';
  let sendCruiseReason = '';
  if (busyReason) sendCruiseReason = busyReason;
  else if (!caps?.canNavCommand) sendCruiseReason = caps?.navReason || '当前不可发送巡航目标';
  else if (length < 2) sendCruiseReason = '发送巡航需要至少 2 个点';
  else if (length > NAV_MAX_WAYPOINTS) sendCruiseReason = `最多 ${NAV_MAX_WAYPOINTS} 个点`;
  const cancelReason = busyReason ||
    (!caps?.canNavCancel ? (caps?.navCancelReason || '当前不可取消导航') : '');
  const editReason = busyReason ||
    (!caps?.canEditNav ? (caps?.editNavReason || '当前不可编辑目标点') : '');
  return {
    canSendGoal: sendGoalReason === '',
    sendGoalReason,
    canSendCruise: sendCruiseReason === '',
    sendCruiseReason,
    canCancel: cancelReason === '',
    cancelReason,
    canEdit: editReason === '',
    editReason,
  };
}

export function describeNavPoint(point, index) {
  return `#${index + 1} (${formatNumber(point?.x, 2)}, ${formatNumber(point?.y, 2)})`;
}

export function describeNavDraft(draft) {
  const list = Array.isArray(draft) ? draft : [];
  if (list.length === 0) return '草稿: 0 点（点击地图添加目标点/巡航点）';
  const kind = list.length === 1 ? '单目标' :
    (list.length <= NAV_MAX_WAYPOINTS ? '巡航' : '超出上限');
  const limit = list.length >= NAV_MAX_WAYPOINTS ? ' · 已达 64 点上限' : '';
  return `草稿: ${list.length} 点 · ${kind}${limit}`;
}

export function describeNavFailure({ telemetry = null, lastResult = null } = {}) {
  if (lastResult && !lastResult.accepted) {
    const kind = lastResult.type === 'nav_cancel_result' ? '取消' : '目标点';
    const reason = describeReason(lastResult.reason || '') || '未知原因';
    return `${kind}被拒绝: ${reason}${lastResult.detail ? ` (${lastResult.detail})` : ''}`;
  }
  const state = String(telemetry?.nav?.state || '').toLowerCase();
  if (state === 'aborted') return 'Nav2 目标失败 (aborted)';
  if (state === 'canceled') return '导航已取消';
  return '';
}

export function describeNavResult(lastResult) {
  if (!lastResult) return '—';
  const kind = lastResult.type === 'nav_cancel_result' ? '取消' : '目标点';
  if (!lastResult.accepted) {
    const reason = describeReason(lastResult.reason || '') || '未知原因';
    return `${kind}被拒绝: ${reason}${lastResult.detail ? ` (${lastResult.detail})` : ''}`;
  }
  const parts = [`${kind}已接受`];
  if (lastResult.activeGoalId) parts.push(`goal ${lastResult.activeGoalId}`);
  if (lastResult.navState) parts.push(`Nav2 ${lastResult.navState}`);
  if (lastResult.waypointCount > 0) parts.push(`${lastResult.waypointCount} 点`);
  return parts.join(' · ');
}

export const NAV_REASON_LABELS = {
  no_map: '地图快照尚未就绪',
  invalid_canvas: '地图画布尺寸无效',
  invalid_click: '点击位置无效',
  unsupported_frame: '地图坐标系不是 map/odom',
  outside_map: '点击位置不在地图范围内',
  invalid_point: '目标点坐标无效',
  max_waypoints: `最多 ${NAV_MAX_WAYPOINTS} 个点`,
  map_to_odom_unavailable: '局部代价地图缺少有效 map_to_odom，无法换算到 map',
  invalid_index: '目标点序号无效',
  forbidden: '当前角色只读',
  unauthorized: '未认证或会话无效',
  busy: '已有 Nav2 目标或请求进行中',
  invalid_state: '当前状态不允许',
  timeout: '请求超时',
  estop_latched: 'E-stop 已锁存',
  motion_disarmed: '运动未重新武装',
};

export function describeNavReason(reason) {
  return NAV_REASON_LABELS[reason] || describeReason(reason) || '操作失败';
}
