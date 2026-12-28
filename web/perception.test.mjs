import { test } from 'node:test';
import assert from 'node:assert/strict';
import {
  DEFAULT_PERCEPTION_POLICY, PERCEPTION_FLAGS, PERCEPTION_HEADER_BYTES,
  PERCEPTION_MAGIC, PERCEPTION_MAX_BYTES, PERCEPTION_SCHEMA_VERSION,
  acceptPerceptionMessage, computeAlignment, decodeObjectMask, decodeRleMask,
  depthToRgba, evaluatePerception, maskImageRect, parsePerceptionMessage,
  predictObjectAt,
} from './perception.js';
import { videoRtpTimestampFromCaptureMonoMs } from './media-observation.js';

function varint(value) {
  const out = [];
  let v = value;
  do {
    let byte = v & 0x7f;
    v = Math.floor(v / 128);
    if (v !== 0) byte |= 0x80;
    out.push(byte);
  } while (v !== 0);
  return out;
}

function rleEncode(data) {
  const out = [];
  let current = data[0] ? 1 : 0;
  let run = 0;
  for (const value of data) {
    const bit = value ? 1 : 0;
    if (bit === current) { run += 1; } else {
      out.push(...varint(run), ...varint(current));
      current = bit;
      run = 1;
    }
  }
  out.push(...varint(run), ...varint(current));
  return out;
}

function defaultObject(overrides = {}) {
  return {
    track_id: 1,
    class_id: 0,
    class_name: 'person',
    confidence: 0.9,
    state: 'active',
    age_ms: 500,
    time_since_update_ms: 0,
    hits: 5,
    box2d_capture: [700, 300, 800, 600],
    mask: null,
    mask_px: 0,
    r_class_used: 0,
    has_3d: true,
    z_depth_m: 5.0,
    surface_method: 'mask_depth',
    cut: { left: false, right: false, bottom: false, mask_touch: false },
    pos_cam_capture: [0, 0, 5],
    pos_map_capture: [0, 0, 5],
    vel_world: [0, 0, 0],
    speed_mps: 0,
    speed_kmh: 0,
    vel_state: 'valid',
    vel_samples: 10,
    vel_coverage: 1,
    vel_age_ms: 0,
    vel_sigma_mps: 0,
    moving: false,
    moving_threshold_mps: 1.389,
    comp_mode: 'ego',
    pred_pos_map: [0, 0, 5],
    pred_pos_base_link: [0, 0, 5],
    pred_pixel: [768, 432],
    pred_residual_sigma_m: 0.05,
    pred_residual_px: 1,
    pred_budget_ok: true,
    predict_valid_until_ts_us: 2_000_000,
    gate: 'solid',
    out_of_fov: false,
    occluded: false,
    live_draw: true,
    omit_reason: '',
    ...overrides,
  };
}

function defaultMeta(overrides = {}) {
  return {
    schema: 'av-perception',
    schema_version: PERCEPTION_SCHEMA_VERSION,
    frame_id: 42,
    capture_ts_us: 1_000_000,
    fusion_ts_us: 1_000_000,
    publish_ts_us: 1_000_000,
    depth_valid: true,
    depth_frame_id: 42,
    depth_age_ms: 0,
    comp_mode: 'ego',
    seg: {
      valid: true, input_width: 640, input_height: 640, mode: 'letterbox',
      image_width: 1536, image_height: 864, resized_width: 1280, resized_height: 720,
      pad_left: 0, pad_top: 140,
    },
    k: {
      valid: true, fx: 1000, fy: 1000, cx: 768, cy: 432,
      width: 1536, height: 864, source: 'test', calibration_version: 'v1',
    },
    eis: {
      valid: true, virtual_rotation: [1, 0, 0, 0, 1, 0, 0, 0, 1],
      source_crop: [0, 0, 1536, 864], calibration_version: 'v1',
    },
    depth: {
      valid: true, frame_id: 42, age_ms: 0, width: 0, height: 0,
      unit: 'mm', scale_m: 0.001, downsampled: false,
    },
    plane: {
      valid: true, n: [0, -1, 0], d0: 0, camera_height_m: 0.5,
      inlier_ratio: 0.9, residual_m: 0.02, inliers: 100, candidates: 120,
    },
    ego: {
      capture: { valid: true, frame_id: 'map', position: [0, 0, 0], quaternion: [0, 0, 0, 1] },
      publish: { valid: true, frame_id: 'map', position: [0, 0, 0], quaternion: [0, 0, 0, 1] },
      base_from_camera: { valid: true, t: [0, 0, 0], q: [0, 0, 0, 1] },
    },
    comp_policy: {
      solid_px: 2, warn_px: 8, hide_px: 8, pos_budget_m: 0.2,
      ttl_ms: 300, tau_decay_s: 0.5, max_pred_age_s: 1.0, velocity_window_s: 3.0,
    },
    degraded: {
      flag: false, masks_dropped: 0, objects_dropped: 0, depth_downsampled: false,
    },
    objects: [],
    ...overrides,
  };
}

function buildMessage({
  objects = [], depth = null, depthWidth = 0, depthHeight = 0,
  metaOverrides = {}, frameId = 42, captureTsUs = 1_000_000, publishTsUs = 1_000_000,
} = {}) {
  const maskParts = [];
  let maskOffset = 0;
  const metaObjects = objects.map((object) => {
    const copy = { ...defaultObject(), ...object };
    let mask = null;
    if (object.mask) {
      const encoded = rleEncode(object.mask.data);
      mask = {
        space: object.mask.space || 'image', x0: object.mask.x0 || 0,
        y0: object.mask.y0 || 0, w: object.mask.w, h: object.mask.h,
        offset: maskOffset, length: encoded.length,
      };
      maskParts.push(new Uint8Array(encoded));
      maskOffset += encoded.length;
    }
    return { ...copy, mask };
  });
  const depthBytes = depth ? depth.length * 2 : 0;
  const meta = defaultMeta({
    frame_id: frameId, capture_ts_us: captureTsUs, fusion_ts_us: captureTsUs,
    publish_ts_us: publishTsUs,
    depth_valid: Boolean(depth),
    depth: {
      valid: Boolean(depth), frame_id: frameId, age_ms: 0,
      width: depthWidth, height: depthHeight, unit: 'mm', scale_m: 0.001,
      downsampled: false,
    },
    objects: metaObjects,
    ...metaOverrides,
  });
  const metaBytes = new TextEncoder().encode(JSON.stringify(meta));
  const maskBytes = new Uint8Array(maskParts.reduce((n, p) => n + p.length, 0));
  let maskPos = 0;
  for (const part of maskParts) { maskBytes.set(part, maskPos); maskPos += part.length; }
  const payloadBytes = PERCEPTION_HEADER_BYTES + metaBytes.length + depthBytes + maskBytes.length;
  const out = new Uint8Array(4 + payloadBytes);
  const view = new DataView(out.buffer);
  view.setUint32(0, payloadBytes, true);
  view.setUint32(4, PERCEPTION_MAGIC, true);
  view.setUint16(8, PERCEPTION_SCHEMA_VERSION, true);
  let flags = PERCEPTION_FLAGS.segValid | PERCEPTION_FLAGS.kValid |
    PERCEPTION_FLAGS.capturePoseValid | PERCEPTION_FLAGS.publishPoseValid;
  if (depth) flags |= PERCEPTION_FLAGS.depthValid;
  view.setUint16(10, flags, true);
  view.setBigUint64(12, BigInt(frameId), true);
  view.setBigUint64(20, BigInt(captureTsUs), true);
  view.setBigUint64(28, BigInt(captureTsUs), true);
  view.setBigUint64(36, BigInt(publishTsUs), true);
  view.setUint32(44, metaBytes.length, true);
  view.setUint32(48, depthBytes, true);
  view.setUint16(52, depthWidth, true);
  view.setUint16(54, depthHeight, true);
  view.setUint16(56, metaObjects.length, true);
  view.setUint16(58, maskParts.length, true);
  view.setUint32(60, maskBytes.length, true);
  view.setUint32(64, payloadBytes, true);
  out.set(metaBytes, 4 + PERCEPTION_HEADER_BYTES);
  if (depth) {
    const depthStart = 4 + PERCEPTION_HEADER_BYTES + metaBytes.length;
    for (let i = 0; i < depth.length; i += 1) {
      view.setUint16(depthStart + i * 2, depth[i], true);
    }
  }
  out.set(maskBytes, 4 + PERCEPTION_HEADER_BYTES + metaBytes.length + depthBytes);
  return out;
}

const FRAME = {
  frame_id: 42,
  capture_ts_mono_ns: 1_000_000_000,
  pose: {
    map_from_base: { valid: true, translation: [0, 0, 0], rotation: [0, 0, 0, 1] },
    base_from_camera: { valid: true, translation: [0, 0, 0], rotation: [0, 0, 0, 1] },
  },
};

function frameAt(frameId, captureNs) {
  return { ...FRAME, frame_id: frameId, capture_ts_mono_ns: captureNs };
}

test('parses the 64-byte header, metadata, depth, masks and flags', () => {
  const depth = [1000, 0, 2000, 3000];
  const message = buildMessage({
    depth, depthWidth: 2, depthHeight: 2,
    objects: [{
      track_id: 7, class_name: 'car', box2d_capture: [10, 20, 110, 120],
      mask: { space: 'image', x0: 10, y0: 20, w: 2, h: 2, data: [1, 0, 0, 1] },
    }],
  });
  assert.ok(message.byteLength <= PERCEPTION_MAX_BYTES);
  const parsed = parsePerceptionMessage(message);
  assert.equal(parsed.ok, true);
  const msg = parsed.message;
  assert.equal(msg.header.frameId, 42);
  assert.equal(msg.header.captureTsUs, 1_000_000);
  assert.equal(msg.header.objectCount, 1);
  assert.equal(msg.flags.depthValid, true);
  assert.equal(msg.flags.degraded, false);
  assert.equal(msg.objects[0].track_id, 7);
  assert.deepEqual([...msg.depth], depth);
  assert.equal(msg.policy.solidPx, 2);
  assert.equal(msg.policy.ttlMs, 300);
  assert.equal(msg.policy.egoPoseSigmaM, 0.05);
  const mask = decodeObjectMask(msg, msg.objects[0]);
  assert.equal(mask.space, 'image');
  assert.equal(mask.x0, 10);
  assert.deepEqual([...mask.data], [1, 0, 0, 1]);
  assert.deepEqual(maskImageRect(mask, msg.meta), { x: 10, y: 20, w: 2, h: 2 });
});

test('rejects malformed perception messages', () => {
  assert.equal(parsePerceptionMessage(new Uint8Array(10)).reason, 'message_too_short');
  const valid = buildMessage({});
  const badMagic = valid.slice();
  new DataView(badMagic.buffer).setUint32(4, PERCEPTION_MAGIC + 1, true);
  assert.equal(parsePerceptionMessage(badMagic).reason, 'bad_magic');
  const badSchema = valid.slice();
  new DataView(badSchema.buffer).setUint16(8, 2, true);
  assert.equal(parsePerceptionMessage(badSchema).reason, 'unsupported_schema_version');
  const badLength = valid.slice();
  new DataView(badLength.buffer).setUint32(0, 100, true);
  assert.equal(parsePerceptionMessage(badLength).ok, false);
  const mismatch = valid.slice();
  new DataView(mismatch.buffer).setUint16(56, 3, true);
  assert.equal(parsePerceptionMessage(mismatch).ok, false);
  const badDepth = buildMessage({ depth: [1000], depthWidth: 2, depthHeight: 2 });
  assert.equal(parsePerceptionMessage(badDepth).reason, 'depth_bytes_mismatch');
  const truncated = valid.slice(0, valid.byteLength - 1);
  new DataView(truncated.buffer).setUint32(0, truncated.byteLength - 4, true);
  assert.equal(parsePerceptionMessage(truncated).ok, false);
});

test('RLE decoder handles multi-byte runs, rejects bad runs, maps mask spaces', () => {
  const big = new Uint8Array(300).fill(1);
  const encoded = Uint8Array.from(rleEncode(big));
  assert.ok(encoded.length > 2);
  assert.deepEqual([...decodeRleMask(encoded, 300)].slice(0, 5), [1, 1, 1, 1, 1]);
  assert.equal(decodeRleMask(encoded, 299), null);
  assert.equal(decodeRleMask(Uint8Array.from([2, 2]), 2), null);
  const modelMask = { space: 'model', x0: 100, y0: 200, w: 200, h: 100, data: [1] };
  assert.deepEqual(maskImageRect(modelMask, defaultMeta()), {
    x: 120, y: 72, w: 240, h: 120,
  });
  const protoMask = { space: 'proto', x0: 25, y0: 50, w: 40, h: 20, data: [1] };
  assert.deepEqual(maskImageRect(protoMask, defaultMeta()), {
    x: 120, y: 240, w: 192, h: 96,
  });
});

test('alignment uses frame_id and robot monotonic capture timestamps', () => {
  const parsed = parsePerceptionMessage(buildMessage({})).message;
  const same = computeAlignment({ perception: parsed, displayFrame: FRAME });
  assert.equal(same.matched, true);
  assert.equal(same.alignmentMs, 0);
  const other = computeAlignment({ perception: parsed, displayFrame: frameAt(43, 1_033_000_000) });
  assert.equal(other.matched, false);
  assert.equal(other.reason, 'frame_mismatch');
  assert.ok(Math.abs(other.alignmentMs - 33) < 1e-9);
  const noFrameId = { frame_id: undefined, capture_ts_mono_ns: 1_010_000_000 };
  assert.equal(computeAlignment({ perception: parsed, displayFrame: noFrameId }).matched, true);
  const late = computeAlignment({ perception: parsed, displayFrame: frameAt(undefined, 1_050_000_000) });
  assert.equal(late.matched, false);
  assert.equal(computeAlignment({ perception: parsed, displayFrame: null }).alignmentMs, null);
});

test('alignment uses rVFC rtpTimestamp directly and clamps negative overlay delay', () => {
  const parsed = parsePerceptionMessage(buildMessage({})).message;
  // Perception capture is 1_000_000 us = 1000 ms.  A displayed frame captured
  // 50 ms later has rtp_ts derived from 1050 ms; no frame_meta or clock offset
  // is involved in Δ_align.
  const later = computeAlignment({
    perception: parsed,
    displayFrame: null,
    displayRtpTimestamp: videoRtpTimestampFromCaptureMonoMs(1050),
  });
  assert.equal(later.alignmentSource, 'rvfc_rtp');
  assert.ok(Math.abs(later.alignmentMs - 50) < 0.02);
  assert.ok(Math.abs(later.overlayAlignmentMs - 50) < 0.02);
  assert.equal(later.matched, false);
  const older = computeAlignment({
    perception: parsed,
    displayFrame: { ...FRAME, frame_id: 41 },
    displayRtpTimestamp: videoRtpTimestampFromCaptureMonoMs(966.666667),
  });
  assert.equal(older.alignmentSource, 'rvfc_rtp');
  assert.ok(Math.abs(older.alignmentMs + 33.333333) < 0.02);
  assert.equal(older.overlayAlignmentMs, 0);
  assert.equal(older.matched, false);
  assert.equal(older.reason, 'frame_mismatch');
  // 32-bit RTP wrap is unwrapped near t_c.
  const beforeWrap = (2 ** 32) / 90;
  const wrapped = computeAlignment({
    perception: { header: { captureTsUs: beforeWrap * 1000, frameId: 42 } },
    displayFrame: null,
    displayRtpTimestamp: videoRtpTimestampFromCaptureMonoMs(beforeWrap - 50),
  });
  assert.ok(Math.abs(wrapped.alignmentMs + 50) < 0.02);
  assert.equal(wrapped.overlayAlignmentMs, 0);
  const evaluated = evaluatePerception({
    perception: parsed,
    displayFrame: FRAME,
    displayRtpTimestamp: videoRtpTimestampFromCaptureMonoMs(1050),
    nowRobotMs: 1000,
  });
  assert.equal(evaluated.alignmentSource, 'rvfc_rtp');
  assert.ok(Math.abs(evaluated.alignmentMs - 50) < 0.02);
  assert.ok(Math.abs(evaluated.overlayAlignmentMs - 50) < 0.02);
});

test('matched capture overlay is the default and draws boxes, masks and depth', () => {
  const parsed = parsePerceptionMessage(buildMessage({
    depth: [1000, 2000], depthWidth: 2, depthHeight: 1,
    objects: [
      { track_id: 1, mask: { space: 'image', x0: 700, y0: 300, w: 2, h: 2, data: [1, 1, 1, 1] } },
      { track_id: 2, state: 'lost', box2d_capture: [0, 0, 10, 10] },
      { track_id: 3, occluded: true },
    ],
  })).message;
  const result = evaluatePerception({
    perception: parsed, displayFrame: FRAME, nowRobotMs: 1000,
  });
  assert.equal(result.mode, 'matched');
  assert.equal(result.matched, true);
  assert.equal(result.drawable, true);
  assert.equal(result.drawMasks, true);
  assert.equal(result.drawDepth, true);
  assert.equal(result.objects[0].drawable, true);
  assert.deepEqual(result.objects[0].box, [700, 300, 800, 600]);
  assert.equal(result.objects[1].drawable, false);
  assert.equal(result.objects[1].reason, 'lost');
  assert.equal(result.objects[2].reason, 'occluded');
  const mismatch = evaluatePerception({
    perception: parsed, displayFrame: frameAt(99, 2_000_000_000), nowRobotMs: 1000,
  });
  assert.equal(mismatch.drawable, false);
  assert.equal(mismatch.reason, 'frame_mismatch');
  const off = evaluatePerception({
    perception: parsed, displayFrame: FRAME, nowRobotMs: 1000, mode: 'off',
  });
  assert.equal(off.reason, 'off');
});

test('TTL expiry hides the result at 300 ms, matching frame timestamp tolerance', () => {
  const parsed = parsePerceptionMessage(buildMessage({
    publishTsUs: 1_000_000, captureTsUs: 1_000_000,
    objects: [defaultObject()],
  })).message;
  const fresh = evaluatePerception({
    perception: parsed, displayFrame: FRAME, nowRobotMs: 1300,
  });
  assert.equal(fresh.expired, false);
  assert.equal(fresh.drawable, true);
  const expired = evaluatePerception({
    perception: parsed, displayFrame: FRAME, nowRobotMs: 1301,
  });
  assert.equal(expired.expired, true);
  assert.equal(expired.drawable, false);
  assert.equal(expired.reason, 'expired');
  const fallback = evaluatePerception({
    perception: parsed, displayFrame: frameAt(42, 1_200_000_000), nowRobotMs: null,
  });
  assert.equal(fallback.expired, false);
  assert.equal(fallback.drawable, true);
});

test('live overlay applies the 2/8 px gate through ego+CV compensation', () => {
  const liveAt = (objectOverrides = {}, options = {}) => {
    const publishTsUs = options.publishTsUs ?? 1_000_000;
    const parsed = parsePerceptionMessage(buildMessage({
      publishTsUs, captureTsUs: publishTsUs,
      objects: [defaultObject({
        box2d_capture: [700, 300, 800, 600], pos_map_capture: [0, 0, 50],
        predict_valid_until_ts_us: publishTsUs + 1_000_000,
        ...objectOverrides,
      })],
      metaOverrides: options.metaOverrides || {},
    })).message;
    return evaluatePerception({
      perception: parsed,
      displayFrame: {
        ...FRAME,
        capture_ts_mono_ns: options.displayNs ?? publishTsUs * 1000,
      },
      nowRobotMs: options.nowRobotMs ?? publishTsUs / 1000,
      mode: 'live',
    });
  };
  const solid = liveAt({ pos_map_capture: [0, 0, 50] });
  assert.equal(solid.drawable, true);
  assert.equal(solid.objects[0].gate, 'solid');
  assert.equal(solid.objects[0].drawable, true);
  assert.ok(Math.abs(solid.objects[0].pixel[0] - 768) < 1e-6);
  assert.ok(Math.abs(solid.objects[0].box[0] - 718) < 1e-6);
  const warn = liveAt({ pos_map_capture: [0, 0, 10] });
  assert.equal(warn.drawable, true);
  assert.equal(warn.objects[0].gate, 'warn');
  const hidden = liveAt({ pos_map_capture: [0, 0, 5] });
  assert.equal(hidden.objects[0].drawable, false);
  assert.equal(hidden.objects[0].reason, 'residual');
  assert.equal(hidden.drawable, false);
  const moving = liveAt({
    pos_map_capture: [0, 0, 10], moving: true, vel_world: [2, 0, 0],
  }, { displayNs: 1_200_000_000, nowRobotMs: 1200 });
  assert.equal(moving.objects[0].predicted, true);
  assert.equal(moving.objects[0].compMode, 'ego_cv');
  assert.ok(Math.abs(moving.objects[0].pixel[0] - (768 + 1000 * 0.2681 / 10)) < 0.5);
  assert.equal(moving.drawMasks, false);
  assert.equal(moving.drawDepth, false);
});

test('live overlay hides occluded, out-of-view, no-velocity, stale and uncalibrated objects', () => {
  const evalLive = (objectOverrides = {}, options = {}) => {
    const publishTsUs = options.publishTsUs ?? 1_000_000;
    const parsed = parsePerceptionMessage(buildMessage({
      publishTsUs, captureTsUs: publishTsUs,
      objects: [defaultObject({
        pos_map_capture: [0, 0, 50], predict_valid_until_ts_us: publishTsUs + 1_000_000,
        ...objectOverrides,
      })],
      metaOverrides: options.metaOverrides || {},
    })).message;
    return evaluatePerception({
      perception: parsed,
      displayFrame: {
        ...FRAME,
        frame_id: options.frameId ?? FRAME.frame_id,
        capture_ts_mono_ns: options.displayNs ?? publishTsUs * 1000,
        pose: options.pose || FRAME.pose,
      },
      nowRobotMs: options.nowRobotMs ?? publishTsUs / 1000,
      mode: 'live',
    });
  };
  assert.equal(evalLive({ occluded: true }).objects[0].reason, 'occluded');
  assert.equal(evalLive({ out_of_fov: true }).objects[0].reason, 'out_of_fov');
  assert.equal(evalLive({ vel_state: 'none' }).objects[0].reason, 'no_velocity');
  assert.equal(evalLive({ state: 'lost' }).objects[0].reason, 'lost');
  const stale = evalLive({ predict_valid_until_ts_us: 500_000 });
  assert.equal(stale.objects[0].reason, 'stale');
  // Missing pose/calibration degrades to the matched capture 2D overlay when
  // the displayed frame is the perception capture frame (ticket 11 §6).
  const noPose = evalLive({}, {
    pose: { map_from_base: { valid: false }, base_from_camera: { valid: false } },
  });
  assert.equal(noPose.reason, 'no_pose');
  assert.equal(noPose.degraded, true);
  assert.equal(noPose.fallback, 'matched');
  assert.equal(noPose.drawable, true);
  assert.equal(noPose.drawMasks, true);
  const noPoseMismatch = evalLive({},
    { frameId: 99, displayNs: 2_000_000_000, pose: { map_from_base: { valid: false }, base_from_camera: { valid: false } } });
  assert.equal(noPoseMismatch.degraded, true);
  assert.equal(noPoseMismatch.fallback, '');
  assert.equal(noPoseMismatch.drawable, false);
  const noK = evalLive({}, {
    metaOverrides: { k: { valid: false, fx: 0, fy: 0, cx: 0, cy: 0, width: 0, height: 0 } },
  });
  assert.equal(noK.reason, 'no_calibration');
  assert.equal(noK.degraded, true);
  assert.equal(noK.fallback, 'matched');
  const noEis = evalLive({}, {
    metaOverrides: { eis: { valid: false, virtual_rotation: [1, 0, 0, 0, 1, 0, 0, 0, 1], source_crop: [0, 0, 1536, 864], calibration_version: 'v1' } },
  });
  assert.equal(noEis.reason, 'no_eis');
  assert.equal(noEis.degraded, true);
  const mismatched = evaluatePerception({
    perception: parsePerceptionMessage(buildMessage({
      objects: [defaultObject({ pos_map_capture: [0, 0, 50], predict_valid_until_ts_us: 2_000_000 })],
    })).message,
    displayFrame: { ...FRAME, k_stab_version: 'v2' },
    nowRobotMs: 1000,
    mode: 'live',
  });
  assert.equal(mismatched.reason, 'calibration_mismatch');
  assert.equal(mismatched.degraded, true);
  assert.equal(mismatched.fallback, 'matched');
});

test('nearest frame metadata uncertainty widens the live residual and is reported', () => {
  const object = defaultObject({ pos_map_capture: [0, 0, 10], moving: true, vel_world: [2, 0, 0] });
  const parsed = parsePerceptionMessage(buildMessage({
    objects: [object], publishTsUs: 1_000_000, captureTsUs: 1_000_000,
  })).message;
  const exact = evaluatePerception({
    perception: parsed, displayFrame: FRAME, nowRobotMs: 1000, mode: 'live',
  });
  const nearest = evaluatePerception({
    perception: parsed,
    displayFrame: { ...FRAME, nearestFrame: true, frameMetaUncertaintyMs: 100 },
    nowRobotMs: 1000, mode: 'live',
  });
  assert.equal(exact.nearestFrame, false);
  assert.equal(nearest.nearestFrame, true);
  assert.equal(nearest.frameMetaUncertaintyMs, 100);
  assert.ok(nearest.objects[0].residualPx > exact.objects[0].residualPx,
    'nearest frame uncertainty increases the residual');
  const invalidMode = evaluatePerception({
    perception: parsed, displayFrame: FRAME, nowRobotMs: 1000, mode: 'bogus',
  });
  assert.equal(invalidMode.reason, 'invalid_mode');
});

test('map prediction decays with tau=0.5 s and stops after 1.0 s', () => {
  const object = defaultObject({
    pos_map_capture: [1, 2, 0], vel_world: [1, 0, 0], moving: true,
    vel_state: 'valid', predict_valid_until_ts_us: 1_000_000,
  });
  const early = predictObjectAt(object, 0, DEFAULT_PERCEPTION_POLICY);
  assert.equal(early.allowed, true);
  assert.ok(Math.abs(early.decay - 1) < 1e-12);
  const mid = predictObjectAt(object, 200_000, DEFAULT_PERCEPTION_POLICY);
  const decay = Math.exp(-0.2 / 0.5);
  assert.ok(Math.abs(mid.decay - decay) < 1e-9);
  assert.ok(Math.abs(mid.position[0] - (1 + decay * 0.2)) < 1e-9);
  assert.equal(predictObjectAt(object, 1_000_001, DEFAULT_PERCEPTION_POLICY), null);
  assert.equal(predictObjectAt(defaultObject({ vel_state: 'none' }), 0, DEFAULT_PERCEPTION_POLICY), null);
});

test('latest-only acceptance and depth colorization', () => {
  const first = parsePerceptionMessage(buildMessage({ publishTsUs: 1_000_000 })).message;
  const second = parsePerceptionMessage(buildMessage({ publishTsUs: 1_100_000 })).message;
  assert.equal(acceptPerceptionMessage(null, first).accepted, true);
  assert.equal(acceptPerceptionMessage(first, second).accepted, true);
  assert.equal(acceptPerceptionMessage(second, first).accepted, false);
  assert.equal(acceptPerceptionMessage(second, second).accepted, false);
  const rgba = depthToRgba(new Uint16Array([0, 1000, 5000]), 3, 1);
  assert.equal(rgba.length, 12);
  assert.equal(rgba[3], 0);
  assert.ok(rgba[7] > 0);
  assert.equal(depthToRgba(null, 1, 1), null);
});
