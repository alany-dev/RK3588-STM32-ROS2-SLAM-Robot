import { test } from 'node:test';
import assert from 'node:assert/strict';
import {
  buildMapScene, canvasToWorld, computeMapViewport, decodeCostmapRgba,
  drawMapScene, mapImageCanvasRect, mapToOdomPoint, odomToMapPoint,
  transformPoint, worldToCanvas,
} from './map-renderer.js';

const SNAPSHOT = {
  kind: 'global', frameId: 'map', width: 100, height: 50, resolution: 0.1,
  originX: -5, originY: -2.5, encoding: 'png', version: 3, msgId: 4, payload: new Uint8Array(0),
};

const TELEMETRY = {
  schema_version: 1, seq: 7, session_role: 'operator', degraded_reason: '',
  pose: { frame_id: 'map', x: 1, y: 2, yaw_rad: 0.5, vx_mps: 0.1, wz_radps: 0.2 },
  nav: {
    state: 'navigating', goal_id: 'g1', source: 'web', goal_distance_m: 1.5,
    goal: { x: 2, y: 3, yaw: 0.2 },
    waypoints: [{ x: 0, y: 0, yaw: 0 }, { x: 2, y: 3, yaw: 0.2 }],
    current_index: 1,
    path: [{ x: 0, y: 0 }, { x: 1, y: 1 }],
    footprint: [{ x: 0.1, y: 0 }, { x: 0.1, y: 0.2 }, { x: -0.1, y: 0.2 }, { x: -0.1, y: 0 }],
    global_map_version: 3, local_map_version: 2,
  },
  vehicle: { control_latency_p95_ms: 1.2, arbiter_latency_p95_ms: 0.2 },
  audio: { ptt_active: false, speaker_muted: false, mic_muted: false, volume: 0.8, degraded: false },
};

const MAP_TO_ODOM = { x: 0.5, y: 0.25, yaw: 0.1, valid: true };

function perceptionMessage({ publishTsUs = 1_000_000, objects = [] } = {}) {
  return {
    header: { frameId: 42, captureTsUs: publishTsUs, publishTsUs },
    meta: { comp_policy: { ttl_ms: 300 } },
    policy: { ttlMs: 300, maxPredAgeS: 1.0, tauDecayS: 0.5, solidPx: 2, warnPx: 8 },
    objects,
  };
}

test('viewport fits the map with uniform scale and round-trips world/canvas points', () => {
  const viewport = computeMapViewport(SNAPSHOT, 420, 220, 10);
  assert.ok(Math.abs(viewport.scale - 40) < 1e-9);
  assert.equal(viewport.empty, false);
  const bottomLeft = worldToCanvas(viewport, -5, -2.5);
  const topRight = worldToCanvas(viewport, 5, 2.5);
  assert.ok(Math.abs(bottomLeft.x - 10) < 1e-9);
  assert.ok(Math.abs(bottomLeft.y - 210) < 1e-9);
  assert.ok(Math.abs(topRight.x - 410) < 1e-9);
  assert.ok(Math.abs(topRight.y - 10) < 1e-9);
  const back = canvasToWorld(viewport, bottomLeft.x, bottomLeft.y);
  assert.ok(Math.abs(back.x + 5) < 1e-9);
  assert.ok(Math.abs(back.y + 2.5) < 1e-9);
  const rect = mapImageCanvasRect(viewport);
  assert.ok(Math.abs(rect.x - 10) < 1e-9);
  assert.ok(Math.abs(rect.y - 10) < 1e-9);
  assert.ok(Math.abs(rect.width - 400) < 1e-9);
  assert.ok(Math.abs(rect.height - 200) < 1e-9);
  assert.equal(computeMapViewport(null, 400, 300).empty, true);
});

test('map and odom frame transforms are inverses and reject invalid transforms', () => {
  const odom = { x: 1, y: 0 };
  const map = odomToMapPoint(odom, MAP_TO_ODOM);
  const back = mapToOdomPoint(map, MAP_TO_ODOM);
  assert.ok(Math.abs(back.x - odom.x) < 1e-9);
  assert.ok(Math.abs(back.y - odom.y) < 1e-9);
  assert.equal(odomToMapPoint(odom, { x: 0, y: 0, yaw: 0, valid: false }), null);
  assert.deepEqual(transformPoint({ x: 2, y: 3 }, 'map', 'map', null), { x: 2, y: 3 });
  assert.deepEqual(transformPoint({ x: 2, y: 3 }, 'odom', 'odom', null), { x: 2, y: 3 });
  assert.equal(transformPoint({ x: 2, y: 3 }, 'map', 'odom', null), null);
});

test('global map scene applies the local map map_to_odom transform to footprint', () => {
  const scene = buildMapScene({
    telemetry: TELEMETRY, toFrame: 'map', mapToOdom: MAP_TO_ODOM,
  });
  assert.deepEqual(scene.pose, {
    x: 1, y: 2, yaw: 0.5, frame: 'map', vx: 0.1, wz: 0.2,
  });
  assert.equal(scene.path.length, 2);
  assert.equal(scene.goal.x, 2);
  assert.equal(scene.goal.y, 3);
  assert.equal(scene.waypoints.length, 2);
  assert.equal(scene.currentIndex, 1);
  assert.equal(scene.navState, 'navigating');
  assert.equal(scene.footprint.length, 4);
  assert.ok(Math.abs(scene.footprint[0].x - (0.5 + Math.cos(0.1) * 0.1)) < 1e-9);
  assert.ok(Math.abs(scene.footprint[0].y - (0.25 + Math.sin(0.1) * 0.1)) < 1e-9);
  assert.deepEqual(scene.targets, []);
});

test('local map scene converts map-frame pose, path, goal and targets into odom', () => {
  const scene = buildMapScene({
    telemetry: TELEMETRY, toFrame: 'odom', mapToOdom: MAP_TO_ODOM,
  });
  const expectedPose = mapToOdomPoint({ x: 1, y: 2 }, MAP_TO_ODOM);
  assert.ok(Math.abs(scene.pose.x - expectedPose.x) < 1e-9);
  assert.ok(Math.abs(scene.pose.y - expectedPose.y) < 1e-9);
  // map_to_odom yaw is subtracted when heading is expressed in odom.
  assert.ok(Math.abs(scene.pose.yaw - (0.5 - 0.1)) < 1e-9);
  const expectedGoal = mapToOdomPoint({ x: 2, y: 3 }, MAP_TO_ODOM);
  assert.ok(Math.abs(scene.goal.x - expectedGoal.x) < 1e-9);
  assert.ok(Math.abs(scene.goal.yaw - (0.2 - 0.1)) < 1e-9);
  assert.ok(Math.abs(scene.waypoints[1].yaw - (0.2 - 0.1)) < 1e-9);
  assert.ok(Math.abs(scene.path[1].x - mapToOdomPoint({ x: 1, y: 1 }, MAP_TO_ODOM).x) < 1e-9);
  // Footprint is already odom-frame and stays untouched.
  assert.deepEqual(scene.footprint[0], { x: 0.1, y: 0 });
  // Without map_to_odom, map-frame overlays cannot be placed on odom.
  const blind = buildMapScene({ telemetry: TELEMETRY, toFrame: 'odom', mapToOdom: null });
  assert.equal(blind.pose, null);
  assert.equal(blind.goal, null);
  assert.equal(blind.path.length, 0);
  assert.equal(blind.footprint.length, 4);
});

test('nav goal is omitted while idle and perception targets honour TTL and decay', () => {
  const idle = buildMapScene({
    telemetry: { ...TELEMETRY, nav: { ...TELEMETRY.nav, state: 'idle', goal_id: '', source: '' } },
  });
  assert.equal(idle.goal, null);
  const object = {
    track_id: 5, class_name: 'car', confidence: 0.8, state: 'active',
    pos_map_capture: [1, 0, 5], vel_world: [2, 0, 0], moving: true,
    vel_state: 'valid', speed_mps: 2, vel_age_ms: 0, predict_valid_until_ts_us: 2_000_000,
    pred_residual_sigma_m: 0.1, occluded: false, out_of_fov: false, omit_reason: '',
  };
  const message = perceptionMessage({ publishTsUs: 1_000_000, objects: [object] });
  // Last observation = 2_000_000 - 1_000_000 = 1_000_000 us; at 1.2 s horizon 0.2 s.
  const fresh = buildMapScene({
    telemetry: TELEMETRY, toFrame: 'map', mapToOdom: MAP_TO_ODOM,
    perception: message, nowRobotMs: 1200,
  });
  assert.equal(fresh.perceptionExpired, false);
  assert.equal(fresh.targets.length, 1);
  assert.ok(Math.abs(fresh.targets[0].x - 1) < 1e-9);
  assert.equal(fresh.targets[0].predicted, true);
  const decay = Math.exp(-0.2 / 0.5);
  assert.ok(Math.abs(fresh.targets[0].ghost.x - (1 + 2 * decay * 0.2)) < 1e-9);
  const expired = buildMapScene({
    telemetry: TELEMETRY, toFrame: 'map', mapToOdom: MAP_TO_ODOM,
    perception: message, nowRobotMs: 1301,
  });
  assert.equal(expired.perceptionExpired, true);
  assert.equal(expired.targets.length, 0);
  const impossible = buildMapScene({
    telemetry: TELEMETRY, toFrame: 'map', mapToOdom: MAP_TO_ODOM,
    perception: perceptionMessage({ publishTsUs: 1_000_000, objects: [{ ...object, vel_state: 'none' }] }),
    nowRobotMs: 1200,
  });
  assert.equal(impossible.targets[0].ghost, null);
  assert.equal(impossible.targets[0].predicted, false);
});

test('draft route follows map_to_odom and is drawn as numbered draft markers', () => {
  const scene = buildMapScene({
    telemetry: TELEMETRY, toFrame: 'odom', mapToOdom: MAP_TO_ODOM,
    draft: [{ x: 1, y: 2 }, { x: 3, y: 4 }],
  });
  assert.equal(scene.draft.length, 2);
  const expected = mapToOdomPoint({ x: 1, y: 2 }, MAP_TO_ODOM);
  assert.ok(Math.abs(scene.draft[0].x - expected.x) < 1e-9);
  assert.ok(Math.abs(scene.draft[0].y - expected.y) < 1e-9);
  const global = buildMapScene({ telemetry: TELEMETRY, draft: [{ x: 2, y: 3 }] });
  assert.deepEqual(global.draft, [{ x: 2, y: 3 }]);
  const ctx = recordingContext();
  drawMapScene(ctx, {
    width: 480, height: 260, snapshot: SNAPSHOT, image: { width: 100, height: 50 }, scene,
  });
  const texts = ctx.calls.filter(([name]) => name === 'fillText').map((call) => call[1]);
  assert.ok(texts.includes('1'));
  assert.ok(texts.includes('2'));
  assert.ok(ctx.calls.some(([name]) => name === 'setLineDash'));
});

test('decodes raw costmap bytes into RGBA with transparent unknown and cost gradient', () => {
  const snapshot = {
    encoding: 'raw_u8', width: 2, height: 2,
    payload: new Uint8Array([255, 0, 50, 100]),
  };
  const decoded = decodeCostmapRgba(snapshot);
  assert.equal(decoded.width, 2);
  assert.equal(decoded.height, 2);
  assert.equal(decoded.rgba[3], 0);
  assert.equal(decoded.rgba[7], 20);
  assert.equal(decoded.rgba[8 + 3], 190);
  assert.equal(decoded.rgba[8], 128);
  assert.equal(decoded.rgba[12], 255);
  assert.equal(decoded.rgba[12 + 1], 0);
  assert.equal(decoded.rgba[12 + 3], 240);
  assert.equal(decodeCostmapRgba({ encoding: 'png', width: 2, height: 2, payload: new Uint8Array(4) }), null);
  assert.equal(decodeCostmapRgba({ encoding: 'raw_u8', width: 2, height: 2, payload: new Uint8Array(3) }), null);
});

function recordingContext() {
  const calls = [];
  const handler = {
    get(target, prop) {
      if (prop === 'calls') return calls;
      if (prop === 'measureText') return (text) => ({ width: String(text).length * 7 });
      if (prop in target) return target[prop];
      return (...args) => { calls.push([prop, ...args]); };
    },
    set(target, prop, value) { target[prop] = value; return true; },
  };
  return new Proxy({}, handler);
}

test('drawMapScene draws the map image, overlays and placeholder text', () => {
  const ctx = recordingContext();
  const image = { width: 100, height: 50 };
  const scene = buildMapScene({
    telemetry: TELEMETRY, toFrame: 'map', mapToOdom: MAP_TO_ODOM,
    perception: perceptionMessage({ publishTsUs: 1_000_000, objects: [{
      track_id: 9, class_name: 'person', pos_map_capture: [1, 1, 0],
      vel_world: [0, 0, 0], moving: false, vel_state: 'valid',
      predict_valid_until_ts_us: 2_000_000, pred_residual_sigma_m: 0.1,
    }] }),
    nowRobotMs: 1100,
  });
  const viewport = drawMapScene(ctx, {
    width: 480, height: 260, snapshot: SNAPSHOT, image, scene,
  });
  assert.equal(viewport.empty, false);
  assert.ok(ctx.calls.some(([name]) => name === 'drawImage'));
  const drawImageCall = ctx.calls.find(([name]) => name === 'drawImage');
  assert.equal(drawImageCall[1], image);
  const arcs = ctx.calls.filter(([name]) => name === 'arc');
  assert.ok(arcs.length >= 3, 'goal, waypoint and target markers drawn');
  const texts = ctx.calls.filter(([name]) => name === 'fillText').map((call) => call[1]);
  assert.ok(texts.includes('goal'));
  assert.ok(texts.some((text) => text.includes('person#9')));
  assert.ok(texts.some((text) => text === 'robot'));
  const emptyCtx = recordingContext();
  assert.equal(drawMapScene(emptyCtx, {
    width: 480, height: 260, snapshot: SNAPSHOT, image: null, scene, placeholder: '等待全局地图快照…',
  }), null);
  assert.ok(emptyCtx.calls.some((call) => call[0] === 'fillText' && call[1] === '等待全局地图快照…'));
});
