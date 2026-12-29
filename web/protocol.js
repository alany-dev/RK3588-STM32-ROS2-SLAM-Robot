// Wire protocol helpers for the robot_webrtc Web console (native ES modules, no build step).
// Mirrors the browser-side contract defined by tickets 11/12/13/14/15:
//   - `motion` is a 36-byte little-endian frame on an unreliable unordered channel;
//   - `control` is reliable JSON with paired request_id/result messages;
//   - roles are owned by the signalling service and enforced again by the Data node.

export const MOTION_FRAME_SIZE = 36;
export const MOTION_PROTOCOL_VERSION = 1;
export const MOTION_FRAME_TYPE = 1;
export const MOTION_FLAG_DEADMAN = 1 << 0;
export const MOTION_FLAG_ENABLE = 1 << 1;
export const MOTION_FLAG_ESTOP = 1 << 2;

export const NAV_GOAL_MAX_BYTES = 4096;
export const NAV_MAX_WAYPOINTS = 64;

export const ROLES = ['viewer', 'operator', 'admin'];

export function normalizeRole(role) {
  return ROLES.includes(role) ? role : 'none';
}

// Mirrors robot_webrtc::control::role_allows as a UI-side early check.  The
// Data node always repeats this check; hiding a button is never the security
// boundary.
export function roleAllows(role, type) {
  const normalized = normalizeRole(role);
  switch (type) {
    case 'auth':
      return true;
    case 'status_request':
    case 'status_result':
      return normalized !== 'none';
    case 'force_release_request':
      return normalized === 'admin';
    case 'takeover_request':
    case 'release_request':
    case 'recover_request':
    case 'estop_request':
    case 'rearm_request':
    case 'nav_goal_request':
    case 'nav_cancel_request':
    case 'media_action_request':
      return normalized === 'operator' || normalized === 'admin';
    default:
      return false;
  }
}

export function sanitizeAxis(value) {
  const number = Number(value);
  if (!Number.isFinite(number)) return 0;
  return Math.max(-1, Math.min(1, number));
}

// Returns the 36-byte frame exactly as robot_webrtc::control::parse_motion_frame
// expects it (little endian, 4-byte aligned, five normalized float32 axes).
// Non-finite values are never allowed to become a dangerous override.
export function encodeMotionFrame({
  sequence = 0,
  controlToken = 0,
  senderMonoMs = 0,
  linear = 0,
  steering = 0,
  angular = 0,
  gimbalPan = 0,
  gimbalTilt = 0,
  deadman = false,
  enable = false,
  estopRequest = false,
} = {}) {
  const buffer = new ArrayBuffer(MOTION_FRAME_SIZE);
  const view = new DataView(buffer);
  const flags = (deadman ? MOTION_FLAG_DEADMAN : 0) |
    (enable ? MOTION_FLAG_ENABLE : 0) |
    (estopRequest ? MOTION_FLAG_ESTOP : 0);
  view.setUint8(0, MOTION_PROTOCOL_VERSION);
  view.setUint8(1, MOTION_FRAME_TYPE);
  view.setUint16(2, flags, true);
  view.setUint32(4, Number(sequence) >>> 0, true);
  view.setUint32(8, Number(controlToken) >>> 0, true);
  view.setUint32(12, Number(senderMonoMs) >>> 0, true);
  view.setFloat32(16, sanitizeAxis(linear), true);
  view.setFloat32(20, sanitizeAxis(steering), true);
  view.setFloat32(24, sanitizeAxis(angular), true);
  view.setFloat32(28, sanitizeAxis(gimbalPan), true);
  view.setFloat32(32, sanitizeAxis(gimbalTilt), true);
  return new Uint8Array(buffer);
}

export function decodeMotionFrame(bytes) {
  const source = bytes instanceof ArrayBuffer ? new Uint8Array(bytes) : bytes;
  if (!source || source.length !== MOTION_FRAME_SIZE) return null;
  const view = new DataView(source.buffer, source.byteOffset, source.byteLength);
  const flags = view.getUint16(2, true);
  return {
    version: view.getUint8(0),
    type: view.getUint8(1),
    flags,
    sequence: view.getUint32(4, true),
    controlToken: view.getUint32(8, true),
    senderMonoMs: view.getUint32(12, true),
    linear: view.getFloat32(16, true),
    steering: view.getFloat32(20, true),
    angular: view.getFloat32(24, true),
    gimbalPan: view.getFloat32(28, true),
    gimbalTilt: view.getFloat32(32, true),
    deadman: (flags & MOTION_FLAG_DEADMAN) !== 0,
    enable: (flags & MOTION_FLAG_ENABLE) !== 0,
    estopRequest: (flags & MOTION_FLAG_ESTOP) !== 0,
  };
}

// Builds a reliable `control` event with the common fields every request needs.
// Extra fields are whitelisted per type so a UI bug cannot smuggle an axis or
// token into the wrong request.
export function buildControlEvent(type, {
  sessionId = '',
  requestId = '',
  ...extra
} = {}) {
  if (!type) throw new Error('missing control event type');
  if (type !== 'auth' && !requestId) throw new Error('missing request_id');
  if (!sessionId) throw new Error('missing session_id');
  const event = { type, request_id: requestId, session_id: sessionId };
  switch (type) {
    case 'auth':
      if (typeof extra.session_token === 'string') {
        event.session_token = extra.session_token;
      } else if (extra.token && typeof extra.token.p === 'string') {
        event.token = { p: extra.token.p };
      }
      break;
    case 'takeover_request':
      if (typeof extra.force === 'boolean') event.force = extra.force;
      break;
    case 'recover_request':
      if (extra.target !== 'auto' && extra.target !== 'remote') {
        throw new Error('recover target must be auto or remote');
      }
      event.target = extra.target;
      break;
    case 'estop_request':
      if (typeof extra.reason === 'string') event.reason = extra.reason;
      break;
    case 'nav_goal_request': {
      if (extra.frame_id !== 'map') throw new Error('nav goal frame_id must be map');
      if (!Array.isArray(extra.poses) || extra.poses.length < 1 ||
        extra.poses.length > NAV_MAX_WAYPOINTS) {
        throw new Error('nav goal poses must contain 1..64 waypoints');
      }
      event.frame_id = 'map';
      event.poses = extra.poses.map((pose) => ({
        x: Number(pose.x),
        y: Number(pose.y),
        ...(pose.yaw === undefined ? {} : { yaw: Number(pose.yaw) }),
      }));
      if (JSON.stringify(event).length > NAV_GOAL_MAX_BYTES) {
        throw new Error('nav goal request exceeds 4096 bytes');
      }
      break;
    }
    case 'media_action_request': {
      if (!['hold', 'retry', 'auto'].includes(extra.action)) {
        throw new Error('media action must be hold, retry or auto');
      }
      const allowedTargets = [
        'all', 'capture', 'isp', 'rga', 'eis', 'mpp', 'rknn', 'audio', 'webrtc',
      ];
      const target = extra.target ?? 'all';
      if (!allowedTargets.includes(target)) {
        throw new Error(`unknown media action target ${target}`);
      }
      event.action = extra.action;
      event.target = target;
      break;
    }
    default:
      break;
  }
  return event;
}

export function requestIdFor(counter, prefix = 'req') {
  return `${prefix}-${counter}`;
}
