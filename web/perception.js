// Parser and display-gate logic for the `av-perception` DataChannel (ticket 11
// perception contract, schema version 1 as implemented by the AV node).
//
// Wire format (little-endian):
//   u32 payload_len | 64-byte fixed header | metadata JSON |
//   uint16 depth[mm] (<=192x108) | RLE mask blob
// where payload_len == 64 + metadata_bytes + depth_bytes + mask_bytes and the
// whole message is <= 64 KB.  Masks are (varint run, varint value) pairs cropped
// to the object's box; `space` is image|model|proto.

import { videoCaptureMonoMsFromRtp } from './media-observation.js';

export const PERCEPTION_HEADER_BYTES = 64;
export const PERCEPTION_MAGIC = 0x50435052; // "RPCP" on the wire
export const PERCEPTION_SCHEMA_VERSION = 1;
export const PERCEPTION_MAX_BYTES = 65536;
export const PERCEPTION_MAX_DEPTH_WIDTH = 192;
export const PERCEPTION_MAX_DEPTH_HEIGHT = 108;

export const PERCEPTION_FLAGS = {
  depthValid: 1 << 0,
  segValid: 1 << 1,
  planeValid: 1 << 2,
  capturePoseValid: 1 << 3,
  publishPoseValid: 1 << 4,
  kValid: 1 << 5,
  degraded: 1 << 6,
  depthDownsampled: 1 << 7,
  masksDropped: 1 << 8,
  objectsDropped: 1 << 9,
  eisValid: 1 << 10,
};

// Defaults match CompensationPolicy in perception_compensation.hpp; the
// serialized comp_policy overrides the thresholds that are configurable on
// the robot.
export const DEFAULT_PERCEPTION_POLICY = {
  solidPx: 2.0,
  warnPx: 8.0,
  hidePx: 8.0,
  posBudgetM: 0.2,
  ttlMs: 300.0,
  tauDecayS: 0.5,
  maxPredAgeS: 1.0,
  velocityWindowS: 3.0,
  egoPoseSigmaM: 0.05,
  timeSyncSigmaS: 0.005,
  minPredictionZM: 0.5,
  vMaxPriorMps: 5.0,
  aMaxPriorMps2: 3.0,
};

const MATCH_TOLERANCE_MS = 33.4; // matches one 30 fps frame interval
const VELOCITY_USABLE = new Set(['valid', 'preliminary', 'stale']);

export const PERCEPTION_MODES = ['matched', 'live', 'off'];

export function isPerceptionMode(value) {
  return PERCEPTION_MODES.includes(value);
}

function isFiniteNumber(value) {
  return typeof value === 'number' && Number.isFinite(value);
}

function finiteOr(value, fallback) {
  return isFiniteNumber(value) ? value : fallback;
}

function vec3(value, fallback = [0, 0, 0]) {
  if (!Array.isArray(value) || value.length < 3) return fallback;
  const out = [Number(value[0]), Number(value[1]), Number(value[2])];
  return out.every(Number.isFinite) ? out : fallback;
}

function quat4(value) {
  if (!Array.isArray(value) || value.length < 4) return null;
  const out = [Number(value[0]), Number(value[1]), Number(value[2]), Number(value[3])];
  if (!out.every(Number.isFinite)) return null;
  const norm = Math.hypot(out[0], out[1], out[2], out[3]);
  if (!(norm > 1e-9)) return null;
  return [out[0] / norm, out[1] / norm, out[2] / norm, out[3] / norm];
}

export function normalizePerceptionPolicy(metaPolicy) {
  const raw = metaPolicy && typeof metaPolicy === 'object' ? metaPolicy : {};
  const pick = (snake, camel, fallback) => {
    if (isFiniteNumber(raw[camel])) return raw[camel];
    if (isFiniteNumber(raw[snake])) return raw[snake];
    return fallback;
  };
  return {
    solidPx: pick('solid_px', 'solidPx', DEFAULT_PERCEPTION_POLICY.solidPx),
    warnPx: pick('warn_px', 'warnPx', DEFAULT_PERCEPTION_POLICY.warnPx),
    hidePx: pick('hide_px', 'hidePx', DEFAULT_PERCEPTION_POLICY.hidePx),
    posBudgetM: pick('pos_budget_m', 'posBudgetM', DEFAULT_PERCEPTION_POLICY.posBudgetM),
    ttlMs: pick('ttl_ms', 'ttlMs', DEFAULT_PERCEPTION_POLICY.ttlMs),
    tauDecayS: pick('tau_decay_s', 'tauDecayS', DEFAULT_PERCEPTION_POLICY.tauDecayS),
    maxPredAgeS: pick('max_pred_age_s', 'maxPredAgeS', DEFAULT_PERCEPTION_POLICY.maxPredAgeS),
    velocityWindowS: pick('velocity_window_s', 'velocityWindowS', DEFAULT_PERCEPTION_POLICY.velocityWindowS),
    egoPoseSigmaM: pick('ego_pose_sigma_m', 'egoPoseSigmaM', DEFAULT_PERCEPTION_POLICY.egoPoseSigmaM),
    timeSyncSigmaS: pick('time_sync_sigma_s', 'timeSyncSigmaS', DEFAULT_PERCEPTION_POLICY.timeSyncSigmaS),
    minPredictionZM: pick('min_prediction_z_m', 'minPredictionZM', DEFAULT_PERCEPTION_POLICY.minPredictionZM),
    vMaxPriorMps: pick('v_max_prior_mps', 'vMaxPriorMps', DEFAULT_PERCEPTION_POLICY.vMaxPriorMps),
    aMaxPriorMps2: pick('a_max_prior_mps2', 'aMaxPriorMps2', DEFAULT_PERCEPTION_POLICY.aMaxPriorMps2),
  };
}

export function parsePerceptionMessage(input) {
  const bytes = input instanceof Uint8Array ? input :
    (input instanceof ArrayBuffer ? new Uint8Array(input) : null);
  if (!bytes || bytes.byteLength < 4 + PERCEPTION_HEADER_BYTES) {
    return { ok: false, reason: 'message_too_short' };
  }
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const payloadLen = view.getUint32(0, true);
  if (payloadLen < PERCEPTION_HEADER_BYTES || 4 + payloadLen > bytes.byteLength) {
    return { ok: false, reason: 'length_prefix_mismatch' };
  }
  if (payloadLen > PERCEPTION_MAX_BYTES) {
    return { ok: false, reason: 'message_exceeds_64kb' };
  }
  const magic = view.getUint32(4, true);
  if (magic !== PERCEPTION_MAGIC) return { ok: false, reason: 'bad_magic' };
  const schemaVersion = view.getUint16(8, true);
  if (schemaVersion !== PERCEPTION_SCHEMA_VERSION) {
    return { ok: false, reason: 'unsupported_schema_version' };
  }
  const rawFlags = view.getUint16(10, true);
  const header = {
    magic,
    schemaVersion,
    flags: rawFlags,
    frameId: Number(view.getBigUint64(12, true)),
    captureTsUs: Number(view.getBigUint64(20, true)),
    fusionTsUs: Number(view.getBigUint64(28, true)),
    publishTsUs: Number(view.getBigUint64(36, true)),
    metadataBytes: view.getUint32(44, true),
    depthBytes: view.getUint32(48, true),
    depthWidth: view.getUint16(52, true),
    depthHeight: view.getUint16(54, true),
    objectCount: view.getUint16(56, true),
    maskCount: view.getUint16(58, true),
    maskBytes: view.getUint32(60, true),
    payloadBytes: view.getUint32(64, true),
  };
  if (header.payloadBytes !== payloadLen) {
    return { ok: false, reason: 'payload_length_mismatch' };
  }
  if (PERCEPTION_HEADER_BYTES + header.metadataBytes + header.depthBytes +
    header.maskBytes !== header.payloadBytes) {
    return { ok: false, reason: 'section_lengths_mismatch' };
  }
  if (header.depthWidth > PERCEPTION_MAX_DEPTH_WIDTH ||
    header.depthHeight > PERCEPTION_MAX_DEPTH_HEIGHT) {
    return { ok: false, reason: 'depth_dimensions_too_large' };
  }
  if (header.depthWidth * header.depthHeight * 2 !== header.depthBytes) {
    return { ok: false, reason: 'depth_bytes_mismatch' };
  }
  const metadataStart = 4 + PERCEPTION_HEADER_BYTES;
  const depthStart = metadataStart + header.metadataBytes;
  const maskStart = depthStart + header.depthBytes;
  if (maskStart + header.maskBytes > bytes.byteLength) {
    return { ok: false, reason: 'sections_out_of_range' };
  }
  let meta;
  try {
    meta = JSON.parse(new TextDecoder().decode(
      bytes.subarray(metadataStart, depthStart)));
  } catch (error) {
    return { ok: false, reason: 'metadata_json_invalid' };
  }
  if (!meta || typeof meta !== 'object') {
    return { ok: false, reason: 'metadata_not_object' };
  }
  if (meta.schema !== undefined && meta.schema !== 'av-perception') {
    return { ok: false, reason: 'metadata_schema_mismatch' };
  }
  if (meta.schema_version !== undefined &&
    meta.schema_version !== PERCEPTION_SCHEMA_VERSION) {
    return { ok: false, reason: 'metadata_schema_version_mismatch' };
  }
  const objects = meta.objects;
  if (!Array.isArray(objects)) {
    return { ok: false, reason: 'objects_missing' };
  }
  if (objects.length !== header.objectCount) {
    return { ok: false, reason: 'object_count_mismatch' };
  }
  let maskCount = 0;
  for (const object of objects) {
    if (!object || typeof object !== 'object') {
      return { ok: false, reason: 'object_invalid' };
    }
    const mask = object.mask;
    if (mask && typeof mask === 'object') {
      maskCount += 1;
      const offset = Number(mask.offset);
      const length = Number(mask.length);
      if (!Number.isInteger(offset) || !Number.isInteger(length) ||
        offset < 0 || length <= 0 || offset + length > header.maskBytes) {
        return { ok: false, reason: 'mask_range_invalid' };
      }
      const width = Number(mask.w);
      const height = Number(mask.h);
      if (!Number.isInteger(width) || !Number.isInteger(height) ||
        width <= 0 || height <= 0) {
        return { ok: false, reason: 'mask_geometry_invalid' };
      }
    }
  }
  if (maskCount !== header.maskCount) {
    return { ok: false, reason: 'mask_count_mismatch' };
  }
  let depth = null;
  if (header.depthBytes > 0) {
    depth = new Uint16Array(header.depthWidth * header.depthHeight);
    for (let i = 0; i < depth.length; i += 1) {
      depth[i] = view.getUint16(depthStart + i * 2, true);
    }
  }
  const flags = {};
  for (const [name, bit] of Object.entries(PERCEPTION_FLAGS)) {
    flags[name] = (rawFlags & bit) !== 0;
  }
  const maskBlob = bytes.subarray(maskStart, maskStart + header.maskBytes);
  return {
    ok: true,
    message: {
      header,
      flags,
      meta,
      objects,
      depth,
      depthWidth: header.depthWidth,
      depthHeight: header.depthHeight,
      maskBlob,
      policy: normalizePerceptionPolicy(meta.comp_policy),
    },
  };
}

export function decodeRleMask(data, count) {
  if (!data || count <= 0) return null;
  const out = new Uint8Array(count);
  let pos = 0;
  let filled = 0;
  const readVarint = () => {
    let value = 0;
    let shift = 0;
    while (pos < data.length) {
      const byte = data[pos];
      pos += 1;
      value += (byte & 0x7f) * (2 ** shift);
      if ((byte & 0x80) === 0) return value;
      shift += 7;
      if (shift > 63) return null;
    }
    return null;
  };
  while (pos < data.length) {
    const run = readVarint();
    const value = readVarint();
    if (run === null || value === null || value > 1 || run > count ||
      filled + run > count) {
      return null;
    }
    out.fill(value, filled, filled + run);
    filled += run;
  }
  return filled === count ? out : null;
}

export function decodeObjectMask(message, object) {
  const mask = object && object.mask;
  if (!mask || typeof mask !== 'object') return null;
  const offset = Number(mask.offset);
  const length = Number(mask.length);
  const w = Number(mask.w);
  const h = Number(mask.h);
  if (!Number.isInteger(offset) || !Number.isInteger(length) ||
    offset < 0 || length <= 0 || offset + length > message.maskBlob.length ||
    w <= 0 || h <= 0) {
    return null;
  }
  const data = decodeRleMask(message.maskBlob.subarray(offset, offset + length), w * h);
  if (!data) return null;
  return {
    space: mask.space || 'image',
    x0: Number(mask.x0) || 0,
    y0: Number(mask.y0) || 0,
    w,
    h,
    data,
  };
}

// Destination rectangle of a mask in stabilized image pixels.  `image` masks
// are already in image coordinates; `model` masks are in the letterboxed seg
// input and `proto` masks in the prototype grid (input/4), both mapped through
// meta.seg's letterbox geometry.
export function maskImageRect(mask, meta) {
  const seg = (meta && meta.seg) || {};
  const k = (meta && meta.k) || {};
  const inputW = finiteOr(Number(seg.input_width), 640);
  const inputH = finiteOr(Number(seg.input_height), 640);
  const imageW = finiteOr(Number(seg.image_width), finiteOr(Number(k.width), inputW));
  const imageH = finiteOr(Number(seg.image_height), finiteOr(Number(k.height), inputH));
  const resizedW = finiteOr(Number(seg.resized_width), inputW);
  const resizedH = finiteOr(Number(seg.resized_height), inputH);
  const padLeft = finiteOr(Number(seg.pad_left), 0);
  const padTop = finiteOr(Number(seg.pad_top), 0);
  if (!(imageW > 0) || !(imageH > 0) || !(resizedW > 0) || !(resizedH > 0)) {
    return null;
  }
  const space = mask.space;
  if (space === 'image') {
    return { x: mask.x0, y: mask.y0, w: mask.w, h: mask.h };
  }
  if (space === 'proto') {
    const protoW = Math.max(1, inputW / 4);
    const protoH = Math.max(1, inputH / 4);
    const scaleX = inputW / protoW * imageW / resizedW;
    const scaleY = inputH / protoH * imageH / resizedH;
    return {
      x: mask.x0 * scaleX,
      y: mask.y0 * scaleY,
      w: mask.w * scaleX,
      h: mask.h * scaleY,
    };
  }
  // model space (letterboxed seg input, 640x640)
  const scaleX = imageW / resizedW;
  const scaleY = imageH / resizedH;
  return {
    x: (mask.x0 - padLeft) * scaleX,
    y: (mask.y0 - padTop) * scaleY,
    w: mask.w * scaleX,
    h: mask.h * scaleY,
  };
}

// --------------------------------------------------------------------------
// Perception result acceptance (latest-only) and alignment
// --------------------------------------------------------------------------

export function acceptPerceptionMessage(previous, message) {
  if (!message || !message.header) {
    return { accepted: false, reason: 'invalid' };
  }
  if (previous && previous.header &&
    message.header.publishTsUs <= previous.header.publishTsUs) {
    return { accepted: false, reason: 'older_or_duplicate' };
  }
  return { accepted: true, reason: '' };
}

// Alignment latency is defined in the robot monotonic clock:
//   Δ_align = t_v − t_c
// where t_v is the displayed frame's capture time and t_c is the perception
// capture time.  When rVFC reports metadata.rtpTimestamp, t_v is derived
// directly from that 90 kHz timestamp (unwrapped near t_c) without using the
// clock-offset estimate or waiting for a frame_meta table entry.  The
// frame_meta capture_ts_mono_ns path remains as a fallback for callers/tests
// that do not have an RTP timestamp.  Negative Δ_align means the displayed
// frame is older than the perception result; overlayAlignmentMs clamps it to 0
// so the overlay waits for the matching frame instead of predicting the future.
export function computeAlignment({
  perception, displayFrame, displayRtpTimestamp = null,
}) {
  const tCaptureUs = perception?.header?.captureTsUs;
  const displayTsNs = displayFrame?.capture_ts_mono_ns;
  if (!isFiniteNumber(tCaptureUs)) {
    return { matched: false, alignmentMs: null, reason: 'missing_timestamps' };
  }
  const tCaptureMs = Number(tCaptureUs) / 1000;
  let alignmentMs = null;
  let alignmentSource = '';
  if (displayRtpTimestamp !== null && displayRtpTimestamp !== undefined &&
    isFiniteNumber(Number(displayRtpTimestamp))) {
    alignmentMs = videoCaptureMonoMsFromRtp(
      Number(displayRtpTimestamp), tCaptureMs) - tCaptureMs;
    alignmentSource = 'rvfc_rtp';
  } else if (isFiniteNumber(displayTsNs)) {
    alignmentMs = Number(displayTsNs) / 1e6 - tCaptureMs;
    alignmentSource = 'frame_meta';
  }
  if (alignmentMs === null) {
    return { matched: false, alignmentMs: null, reason: 'missing_timestamps' };
  }
  const overlayAlignmentMs = Math.max(0, alignmentMs);
  const perceptionFrameId = perception.header.frameId;
  const displayFrameId = displayFrame?.frame_id;
  if (displayFrameId !== undefined && displayFrameId !== null &&
    isFiniteNumber(Number(displayFrameId))) {
    const sameFrame = Number(displayFrameId) === Number(perceptionFrameId);
    if (sameFrame) {
      return {
        matched: true,
        alignmentMs,
        overlayAlignmentMs,
        alignmentSource,
        reason: '',
      };
    }
    if (alignmentSource === 'rvfc_rtp' && displayFrame?.nearestFrame) {
      // The nearest frame_meta entry is only a pose/geometry fallback; the
      // rVFC RTP timestamp remains authoritative for frame matching.
      const matched = Math.abs(alignmentMs) <= MATCH_TOLERANCE_MS;
      return {
        matched,
        alignmentMs,
        overlayAlignmentMs,
        alignmentSource,
        reason: matched ? '' : 'not_matched_frame',
      };
    }
    return {
      matched: false,
      alignmentMs,
      overlayAlignmentMs,
      alignmentSource,
      reason: 'frame_mismatch',
    };
  }
  const matched = Math.abs(alignmentMs) <= MATCH_TOLERANCE_MS;
  return {
    matched,
    alignmentMs,
    overlayAlignmentMs,
    alignmentSource,
    reason: matched ? '' : 'not_matched_frame',
  };
}

// --------------------------------------------------------------------------
// 3D compensation for the live overlay and the map-view ghost
// --------------------------------------------------------------------------

function quatRotate(q, v) {
  const [qx, qy, qz, qw] = q;
  const [vx, vy, vz] = v;
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  return [
    vx + qw * tx + (qy * tz - qz * ty),
    vy + qw * ty + (qz * tx - qx * tz),
    vz + qw * tz + (qx * ty - qy * tx),
  ];
}

function quatInverse(q) {
  return [-q[0], -q[1], -q[2], q[3]];
}

function inverseTransform(transform, point) {
  const rotated = quatRotate(quatInverse(transform.q), [
    point[0] - transform.t[0],
    point[1] - transform.t[1],
    point[2] - transform.t[2],
  ]);
  return rotated;
}

function poseFromFramePose(pose, childKey) {
  if (!pose || typeof pose !== 'object') return null;
  const raw = childKey ? pose[childKey] : pose;
  if (!raw || raw.valid === false) return null;
  const t = vec3(raw.translation ?? raw.t, null);
  const q = quat4(raw.rotation ?? raw.q);
  if (!t || !q) return null;
  return { t, q };
}

// Position at `atTsUs` using the same decayed constant-velocity rule as
// compensate_target() on the robot: v_eff = v * exp(-age / tau), prediction
// stops after max_pred_age_s since the last observation.  Returns null when
// prediction is not allowed (no usable velocity or too old).
export function predictObjectAt(
  object, atTsUs, policy = DEFAULT_PERCEPTION_POLICY, publishTsUs = null) {
  const p = { ...DEFAULT_PERCEPTION_POLICY, ...policy };
  if (!VELOCITY_USABLE.has(object.vel_state)) return null;
  const validUntilUs = Number(object.predict_valid_until_ts_us);
  const velAgeUs = Number(object.vel_age_ms) * 1000;
  const lastObsUs = Number.isFinite(validUntilUs) && validUntilUs > 0
    ? validUntilUs - p.maxPredAgeS * 1e6
    : (Number.isFinite(publishTsUs) && Number.isFinite(velAgeUs)
      ? publishTsUs - velAgeUs
      : atTsUs);
  const horizonS = Math.max(0, (atTsUs - lastObsUs) / 1e6);
  if (horizonS > p.maxPredAgeS + 1e-9) return null;
  const decay = p.tauDecayS > 0 ? Math.exp(-horizonS / p.tauDecayS) : 1;
  const velocity = vec3(object.vel_world);
  const position = vec3(object.pos_map_capture);
  const vx = velocity[0] * decay;
  const vy = velocity[1] * decay;
  const vz = velocity[2] * decay;
  const corr = [vx * horizonS, vy * horizonS, vz * horizonS];
  return {
    allowed: true,
    moving: Boolean(object.moving),
    horizonS,
    decay,
    validUntilUs,
    position: [
      position[0] + corr[0], position[1] + corr[1], position[2] + corr[2],
    ],
  };
}

function projectToPixel(pointMap, mapFromBase, baseFromCamera, k, policy) {
  const pointBase = inverseTransform(mapFromBase, pointMap);
  const pointCamera = inverseTransform(baseFromCamera, pointBase);
  if (!(pointCamera[2] > policy.minPredictionZM)) {
    return { projected: false, outOfFov: true, pointCamera, u: 0, v: 0 };
  }
  const u = k.fx * pointCamera[0] / pointCamera[2] + k.cx;
  const v = k.fy * pointCamera[1] / pointCamera[2] + k.cy;
  const inFov = u >= 0 && v >= 0 && u < k.width && v < k.height;
  return { projected: inFov, outOfFov: !inFov, pointCamera, u, v };
}

// Evaluates one object for the gated live-frame overlay at the displayed frame
// time: ego-only or ego+CV compensation, uncertainty/residual budget and the
// 2 px / 8 px solid/warn/hide gate.
export function compensateLiveObject({
  object, meta, mapFromBase, baseFromCamera, displayTsNs, policy,
  timeUncertaintyS = 0,
}) {
  const p = { ...DEFAULT_PERCEPTION_POLICY, ...policy };
  if (!object || object.has_3d === false) {
    return { drawable: false, reason: 'no_3d' };
  }
  if (object.occluded) return { drawable: false, reason: 'occluded' };
  if (object.out_of_fov) return { drawable: false, reason: 'out_of_fov' };
  if (object.state && object.state !== 'active') {
    return { drawable: false, reason: object.state };
  }
  if (!VELOCITY_USABLE.has(object.vel_state)) {
    return { drawable: false, reason: 'no_velocity' };
  }
  const atTsUs = displayTsNs / 1000;
  const publishTsUs = Number(meta?.publish_ts_us);
  const prediction = predictObjectAt(
    object, atTsUs, p, Number.isFinite(publishTsUs) ? publishTsUs : null);
  if (!prediction) return { drawable: false, reason: 'stale' };
  if (!mapFromBase || !baseFromCamera) {
    return { drawable: false, reason: 'no_pose' };
  }
  const k = meta && meta.k;
  if (!k || k.valid === false || !(Number(k.fx) > 0) || !(Number(k.fy) > 0) ||
    !(Number(k.width) > 0) || !(Number(k.height) > 0)) {
    return { drawable: false, reason: 'no_calibration' };
  }
  const velocity = vec3(object.vel_world);
  const speed = Math.hypot(velocity[0], velocity[1], velocity[2]);
  const sigmaV = Math.max(0, Number(object.vel_sigma_mps) || 0) *
    (object.vel_state === 'preliminary' ? 2 : 1);
  const horizon = prediction.horizonS;
  const termV = sigmaV * horizon;
  const termA = 0.5 * p.aMaxPriorMps2 * horizon * horizon;
  const termEgo = p.egoPoseSigmaM;
  const termTime = speed * (p.timeSyncSigmaS + Math.max(0, timeUncertaintyS));
  const residualSigmaM = Math.sqrt(
    termV * termV + termA * termA + termEgo * termEgo + termTime * termTime);
  const projection = projectToPixel(
    prediction.position, mapFromBase, baseFromCamera, k, p);
  if (projection.outOfFov) {
    return {
      drawable: false, reason: 'out_of_fov', predicted: prediction.moving,
      residualSigmaM, budgetOk: residualSigmaM <= p.posBudgetM,
    };
  }
  const focal = 0.5 * (Number(k.fx) + Number(k.fy));
  const z = Math.max(0.1, projection.pointCamera[2]);
  const residualPx = Math.abs(focal / z) * residualSigmaM;
  const warning = residualPx <= p.solidPx ? 'solid' :
    (residualPx <= Math.min(p.warnPx, p.hidePx) ? 'warn' : 'hide');
  const drawable = warning !== 'hide';
  const box = Array.isArray(object.box2d_capture) && object.box2d_capture.length >= 4
    ? object.box2d_capture.map(Number) : null;
  let predictedBox = null;
  if (box) {
    const width = Math.max(1, box[2] - box[0]);
    const height = Math.max(1, box[3] - box[1]);
    predictedBox = [
      projection.u - width / 2, projection.v - height / 2,
      projection.u + width / 2, projection.v + height / 2,
    ];
  }
  return {
    drawable,
    reason: drawable ? '' : 'residual',
    gate: warning,
    pixel: [projection.u, projection.v],
    box: predictedBox,
    residualPx,
    residualSigmaM,
    budgetOk: residualSigmaM <= p.posBudgetM,
    predicted: prediction.moving,
    compMode: prediction.moving ? 'ego_cv' : 'ego',
    decay: prediction.decay,
    horizonS: horizon,
    velocityUsable: true,
  };
}

function displayPoses(displayFrame, meta) {
  const mapFromBase = poseFromFramePose(displayFrame?.pose?.map_from_base);
  let baseFromCamera = poseFromFramePose(meta?.ego, 'base_from_camera');
  if (!baseFromCamera) {
    baseFromCamera = poseFromFramePose(displayFrame?.pose?.base_from_camera);
  }
  return { mapFromBase, baseFromCamera };
}

function matchedCaptureDecisions(perception) {
  const decisions = [];
  for (const object of perception.objects) {
    const box = Array.isArray(object.box2d_capture) &&
      object.box2d_capture.length >= 4 ? object.box2d_capture.map(Number) : null;
    const boxValid = box && box.every(Number.isFinite) &&
      box[2] > box[0] && box[3] > box[1];
    let reason = '';
    if (object.state && object.state !== 'active') reason = object.state;
    else if (object.occluded) reason = 'occluded';
    else if (!boxValid) reason = 'no_box';
    decisions.push({
      trackId: object.track_id,
      className: object.class_name || 'object',
      confidence: finiteOr(Number(object.confidence), 0),
      state: object.state || 'active',
      occluded: Boolean(object.occluded),
      drawable: reason === '',
      reason,
      box: boxValid ? box : null,
      maskable: Boolean(object.mask),
      velocityState: object.vel_state || 'none',
      speedMps: finiteOr(Number(object.speed_mps), 0),
    });
  }
  const depthValid = Boolean(perception.depth && perception.depth.length > 0);
  return { decisions, depthValid };
}

// Ticket 11 contract: missing ego pose, EIS validity or mismatched calibration
// means no 3D live projection; fall back to the matched capture-frame 2D
// overlay and report degraded.
function liveProjectionIssue(displayFrame, meta) {
  if (!meta?.eis || meta.eis.valid === false) return 'no_eis';
  const kVersion = meta?.k?.calibration_version;
  const frameKVersion = displayFrame?.k_stab_version;
  if (kVersion && frameKVersion && kVersion !== frameKVersion) {
    return 'calibration_mismatch';
  }
  const calibration = meta?.k?.calibration_version || meta?.eis?.calibration_version;
  const frameCalibration = displayFrame?.calibration_version;
  if (calibration && frameCalibration && calibration !== frameCalibration) {
    return 'calibration_mismatch';
  }
  return '';
}

// Decides what can be drawn for the current displayed video frame.  Modes:
//   matched - default; 2D boxes/masks/depth from the capture frame (frame_id or
//             capture timestamp must match the displayed frame)
//   live    - gated reprojection onto the latest displayed frame (2/8 px gate,
//             no masks); requires valid frame pose + EIS + calibration.  When
//             those are missing but the frame matches the capture frame it
//             degrades to the matched 2D overlay and reports `degraded`.
//   off     - nothing drawn
export function evaluatePerception({
  perception, displayFrame = null, nowRobotMs = null, mode = 'matched',
  policy = null, displayRtpTimestamp = null,
}) {
  const empty = {
    mode, drawable: false, reason: '', matched: false, alignmentMs: null,
    overlayAlignmentMs: null, alignmentSource: '',
    expired: false, ageMs: 0, ttlRemainingMs: 0, drawMasks: false,
    drawDepth: false, objects: [], frameId: null, publishTsUs: null,
    degraded: false, degradedReason: '', fallback: '',
    nearestFrame: Boolean(displayFrame?.nearestFrame),
    frameMetaUncertaintyMs: 0,
  };
  if (!perception || !perception.header) {
    return { ...empty, reason: 'no_perception' };
  }
  const p = { ...perception.policy, ...(policy || {}) };
  const publishMs = perception.header.publishTsUs / 1000;
  const fallbackNowMs = isFiniteNumber(displayFrame?.capture_ts_mono_ns)
    ? displayFrame.capture_ts_mono_ns / 1e6 : publishMs;
  const nowMs = isFiniteNumber(nowRobotMs) ? nowRobotMs : fallbackNowMs;
  const ageMs = Math.max(0, nowMs - publishMs);
  const alignment = computeAlignment({
    perception, displayFrame, displayRtpTimestamp,
  });
  const frameUncertaintyMs = Number(displayFrame?.frameMetaUncertaintyMs);
  const base = {
    ...empty,
    frameId: perception.header.frameId,
    publishTsUs: perception.header.publishTsUs,
    ageMs,
    ttlRemainingMs: Math.max(0, p.ttlMs - ageMs),
    alignmentMs: alignment.alignmentMs,
    overlayAlignmentMs: alignment.overlayAlignmentMs,
    alignmentSource: alignment.alignmentSource || '',
    matched: alignment.matched,
    nearestFrame: Boolean(displayFrame?.nearestFrame),
    frameMetaUncertaintyMs: Number.isFinite(frameUncertaintyMs)
      ? Math.max(0, frameUncertaintyMs) : 0,
  };
  if (ageMs > p.ttlMs) {
    return { ...base, expired: true, reason: 'expired' };
  }
  if (!isPerceptionMode(mode)) return { ...base, reason: 'invalid_mode' };
  if (mode === 'off') return { ...base, reason: 'off' };
  if (mode === 'matched') {
    if (!displayFrame) return { ...base, reason: 'no_display_frame' };
    if (!alignment.matched) return { ...base, reason: alignment.reason };
    const { decisions, depthValid } = matchedCaptureDecisions(perception);
    const drawable = decisions.some((entry) => entry.drawable) || depthValid;
    return {
      ...base,
      drawable,
      reason: drawable ? '' : 'no_drawable_objects',
      drawMasks: true,
      drawDepth: depthValid,
      objects: decisions,
    };
  }
  // live gated overlay
  if (!displayFrame) return { ...base, reason: 'no_display_frame' };
  const liveDegraded = (issue) => {
    if (alignment.matched) {
      const { decisions, depthValid } = matchedCaptureDecisions(perception);
      const drawable = decisions.some((entry) => entry.drawable) || depthValid;
      return {
        ...base, mode: 'live', degraded: true, degradedReason: issue,
        fallback: 'matched', drawable, reason: issue,
        drawMasks: drawable, drawDepth: drawable && depthValid,
        objects: decisions,
      };
    }
    return {
      ...base, mode: 'live', degraded: true, degradedReason: issue,
      fallback: '', drawable: false, reason: issue, objects: [],
    };
  };
  const projectionIssue = liveProjectionIssue(displayFrame, perception.meta);
  if (projectionIssue) return liveDegraded(projectionIssue);
  const { mapFromBase, baseFromCamera } = displayPoses(displayFrame, perception.meta);
  if (!mapFromBase || !baseFromCamera) return liveDegraded('no_pose');
  const k = perception.meta && perception.meta.k;
  if (!k || k.valid === false || !(Number(k.fx) > 0) || !(Number(k.fy) > 0) ||
    !(Number(k.width) > 0) || !(Number(k.height) > 0)) {
    return liveDegraded('no_calibration');
  }
  const displayTsNs = isFiniteNumber(displayFrame.capture_ts_mono_ns)
    ? displayFrame.capture_ts_mono_ns : nowMs * 1e6;
  const timeUncertaintyS = base.frameMetaUncertaintyMs / 1000;
  const decisions = [];
  for (const object of perception.objects) {
    const result = compensateLiveObject({
      object, meta: perception.meta, mapFromBase, baseFromCamera,
      displayTsNs, policy: p, timeUncertaintyS,
    });
    decisions.push({
      trackId: object.track_id,
      className: object.class_name || 'object',
      confidence: finiteOr(Number(object.confidence), 0),
      state: object.state || 'active',
      gate: result.gate || 'hide',
      drawable: Boolean(result.drawable),
      reason: result.reason || '',
      box: result.box || null,
      pixel: result.pixel || null,
      residualPx: finiteOr(Number(result.residualPx), 0),
      residualSigmaM: finiteOr(Number(result.residualSigmaM), 0),
      budgetOk: Boolean(result.budgetOk),
      predicted: Boolean(result.predicted),
      compMode: result.compMode || 'none',
      speedMps: finiteOr(Number(object.speed_mps), 0),
    });
  }
  const drawable = decisions.some((entry) => entry.drawable);
  return {
    ...base,
    drawable,
    reason: drawable ? '' : (decisions[0]?.reason || 'no_drawable_objects'),
    drawMasks: false,
    drawDepth: false,
    objects: decisions,
  };
}
// Colorizes the <=192x108 uint16 millimetre depth grid for the matched-frame
// overlay.  0 means missing.  Returns RGBA bytes (row-major).
export function depthToRgba(depth, width, height) {
  if (!depth || !(width > 0) || !(height > 0) || depth.length < width * height) {
    return null;
  }
  const rgba = new Uint8ClampedArray(width * height * 4);
  for (let i = 0; i < width * height; i += 1) {
    const mm = depth[i];
    if (!mm) {
      rgba[i * 4 + 3] = 0;
      continue;
    }
    const t = Math.max(0, Math.min(1, (mm - 300) / (8000 - 300)));
    rgba[i * 4] = Math.round(255 * t);
    rgba[i * 4 + 1] = Math.round(255 * (1 - Math.abs(2 * t - 1)));
    rgba[i * 4 + 2] = Math.round(255 * (1 - t));
    rgba[i * 4 + 3] = 210;
  }
  return rgba;
}
