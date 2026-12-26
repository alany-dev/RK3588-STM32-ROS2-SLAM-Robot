// Map geometry, scene assembly and Canvas 2D drawing for the Web console
// (ticket 17).  Pure transforms/scene building are separated from drawing so
// tests can validate coordinates without a DOM; the same helpers are reusable
// by the map interaction on ticket 18.

import { predictObjectAt, normalizePerceptionPolicy } from './perception.js';

export const DEFAULT_MAP_PADDING = 12;

function finiteNumber(value) {
  return typeof value === 'number' && Number.isFinite(value);
}

function finitePoint(point) {
  return point && finiteNumber(Number(point.x)) && finiteNumber(Number(point.y));
}

// World <-> canvas transform for a snapshot: the whole map is fit with a
// uniform scale (letterboxed into the canvas).
export function computeMapViewport(snapshot, canvasWidth, canvasHeight,
  padding = DEFAULT_MAP_PADDING) {
  const width = Math.max(1, Number(canvasWidth) || 1);
  const height = Math.max(1, Number(canvasHeight) || 1);
  const resolution = Number(snapshot?.resolution) || 0;
  const cols = Number(snapshot?.width) || 0;
  const rows = Number(snapshot?.height) || 0;
  const originX = Number(snapshot?.originX) || 0;
  const originY = Number(snapshot?.originY) || 0;
  const worldWidth = cols * resolution;
  const worldHeight = rows * resolution;
  if (!(worldWidth > 0) || !(worldHeight > 0)) {
    return {
      scale: 1, offsetX: 0, offsetY: 0, width, height,
      worldWidth: 0, worldHeight: 0, originX, originY,
      empty: true,
    };
  }
  const pad = Math.max(0, Math.min(padding, Math.min(width, height) / 4));
  const usableWidth = Math.max(1, width - pad * 2);
  const usableHeight = Math.max(1, height - pad * 2);
  const scale = Math.min(usableWidth / worldWidth, usableHeight / worldHeight);
  const offsetX = pad + (usableWidth - worldWidth * scale) / 2 - originX * scale;
  const offsetY = pad + (usableHeight - worldHeight * scale) / 2 +
    (originY + worldHeight) * scale;
  return {
    scale, offsetX, offsetY, width, height,
    worldWidth, worldHeight, originX, originY, empty: false,
  };
}

export function worldToCanvas(viewport, x, y) {
  return {
    x: viewport.offsetX + Number(x) * viewport.scale,
    y: viewport.offsetY - Number(y) * viewport.scale,
  };
}

export function canvasToWorld(viewport, canvasX, canvasY) {
  return {
    x: (Number(canvasX) - viewport.offsetX) / viewport.scale,
    y: (viewport.offsetY - Number(canvasY)) / viewport.scale,
  };
}

// Canvas destination rectangle of the occupancy/costmap image itself.  Image
// row 0 is the top of the map (max world y), matching map_server PNGs.
export function mapImageCanvasRect(viewport) {
  const left = worldToCanvas(viewport, viewport.originX,
    viewport.originY + viewport.worldHeight);
  return {
    x: left.x,
    y: left.y,
    width: viewport.worldWidth * viewport.scale,
    height: viewport.worldHeight * viewport.scale,
  };
}

function rotate2d(x, y, yaw) {
  const cos = Math.cos(yaw);
  const sin = Math.sin(yaw);
  return { x: cos * x - sin * y, y: sin * x + cos * y };
}

function normalizeMapToOdom(value) {
  if (!value || value.valid === false) return null;
  if (!finiteNumber(Number(value.x)) || !finiteNumber(Number(value.y)) ||
    !finiteNumber(Number(value.yaw))) {
    return null;
  }
  return { x: Number(value.x), y: Number(value.y), yaw: Number(value.yaw), valid: true };
}

export function odomToMapPoint(point, mapToOdom) {
  const transform = normalizeMapToOdom(mapToOdom);
  if (!finitePoint(point) || !transform) return null;
  const rotated = rotate2d(Number(point.x), Number(point.y), transform.yaw);
  return { x: transform.x + rotated.x, y: transform.y + rotated.y };
}

export function mapToOdomPoint(point, mapToOdom) {
  const transform = normalizeMapToOdom(mapToOdom);
  if (!finitePoint(point) || !transform) return null;
  return rotate2d(
    Number(point.x) - transform.x, Number(point.y) - transform.y, -transform.yaw);
}

export function transformPoint(point, fromFrame, toFrame, mapToOdom) {
  if (!finitePoint(point)) return null;
  if (!fromFrame || !toFrame || fromFrame === toFrame) {
    return { x: Number(point.x), y: Number(point.y) };
  }
  if (fromFrame === 'odom' && toFrame === 'map') {
    return odomToMapPoint(point, mapToOdom);
  }
  if (fromFrame === 'map' && toFrame === 'odom') {
    return mapToOdomPoint(point, mapToOdom);
  }
  return null;
}

function resolveMapToOdom(localSnapshot) {
  // Telemetry does not carry map->odom; without the local snapshot metadata the
  // frames stay separate.
  return normalizeMapToOdom(localSnapshot?.mapToOdom || null);
}

function transformYaw(yaw, fromFrame, toFrame, mapToOdom) {
  const current = Number.isFinite(Number(yaw)) ? Number(yaw) : 0;
  if (!fromFrame || !toFrame || fromFrame === toFrame) return current;
  const transform = normalizeMapToOdom(mapToOdom);
  if (!transform) return null;
  if (fromFrame === 'odom' && toFrame === 'map') return current + transform.yaw;
  if (fromFrame === 'map' && toFrame === 'odom') return current - transform.yaw;
  return null;
}

function normalizeSnapshot(snapshot) {
  if (!snapshot) return null;
  return {
    ...snapshot,
    originX: Number(snapshot.originX) || 0,
    originY: Number(snapshot.originY) || 0,
    mapToOdom: normalizeMapToOdom(snapshot.mapToOdom),
  };
}

// Converts a telemetry/perception snapshot into map-frame primitives for one
// canvas.  `toFrame` is the map image's frame (global: map, local: odom);
// `mapToOdom` comes from the local costmap snapshot and is map <- odom.
export function buildMapScene({
  telemetry = null, perception = null, nowRobotMs = 0, toFrame = 'map',
  mapToOdom = null, policy = null, localMap = null, draft = [],
} = {}) {
  const transform = normalizeMapToOdom(mapToOdom) || resolveMapToOdom(localMap);
  const scene = {
    pose: null, footprint: [], path: [], goal: null, waypoints: [],
    currentIndex: 0, navState: '', navSource: '', navGoalId: '',
    targets: [], perceptionExpired: false, draft: [],
  };
  scene.draft = (Array.isArray(draft) ? draft : [])
    .map((point) => transformPoint(point, 'map', toFrame, transform))
    .filter(Boolean);
  if (!telemetry) return scene;
  const pose = telemetry.pose || {};
  const poseX = Number(pose.x);
  const poseY = Number(pose.y);
  if (Number.isFinite(poseX) && Number.isFinite(poseY)) {
    const poseFrame = pose.frame_id || 'map';
    const converted = transformPoint(
      { x: poseX, y: poseY }, poseFrame, toFrame, transform);
    const convertedYaw = transformYaw(pose.yaw_rad, poseFrame, toFrame, transform);
    if (converted && convertedYaw !== null) {
      scene.pose = {
        x: converted.x, y: converted.y,
        yaw: convertedYaw, frame: toFrame,
        vx: Number(pose.vx_mps) || 0, wz: Number(pose.wz_radps) || 0,
      };
    }
  }
  const nav = telemetry.nav || {};
  scene.navState = nav.state || '';
  scene.navSource = nav.source || '';
  scene.navGoalId = nav.goal_id || '';
  scene.currentIndex = Number.isFinite(Number(nav.current_index))
    ? Number(nav.current_index) : 0;
  // /plan and goal/waypoints are in the map frame; footprint comes from
  // local_costmap/published_footprint in the local costmap frame (odom).
  scene.path = (Array.isArray(nav.path) ? nav.path : [])
    .map((point) => transformPoint(point, 'map', toFrame, transform))
    .filter(Boolean);
  scene.footprint = (Array.isArray(nav.footprint) ? nav.footprint : [])
    .map((point) => transformPoint(point, 'odom', toFrame, transform))
    .filter(Boolean);
  scene.waypoints = (Array.isArray(nav.waypoints) ? nav.waypoints : [])
    .map((point) => {
      const converted = transformPoint(point, 'map', toFrame, transform);
      const convertedYaw = transformYaw(point.yaw, 'map', toFrame, transform);
      return converted && convertedYaw !== null ? {
        x: converted.x, y: converted.y, yaw: convertedYaw,
      } : null;
    })
    .filter(Boolean);
  const goal = nav.goal;
  const goalPresent = Boolean(nav.goal_id) || Boolean(nav.source) ||
    (typeof nav.state === 'string' && nav.state !== '' && nav.state !== 'idle' &&
      nav.state !== 'unknown');
  if (goalPresent && goal) {
    const converted = transformPoint(goal, 'map', toFrame, transform);
    const convertedYaw = transformYaw(goal.yaw, 'map', toFrame, transform);
    if (converted && convertedYaw !== null) {
      scene.goal = { x: converted.x, y: converted.y, yaw: convertedYaw };
    }
  }

  if (perception && perception.header) {
    const p = { ...normalizePerceptionPolicy(perception.meta?.comp_policy), ...(policy || {}) };
    const publishMs = perception.header.publishTsUs / 1000;
    const ageMs = Math.max(0, Number(nowRobotMs) - publishMs);
    if (!Number.isFinite(ageMs) || ageMs > p.ttlMs) {
      scene.perceptionExpired = true;
    } else {
      const atTsUs = Number(nowRobotMs) * 1000;
      for (const object of perception.objects || []) {
        const capture = object.pos_map_capture;
        if (!Array.isArray(capture) || capture.length < 2) continue;
        const converted = transformPoint(
          { x: Number(capture[0]), y: Number(capture[1]) }, 'map', toFrame, transform);
        if (!converted) continue;
        const prediction = predictObjectAt(object, atTsUs, p, perception.header.publishTsUs);
        let ghost = null;
        if (prediction && prediction.moving) {
          const convertedGhost = transformPoint(
            { x: prediction.position[0], y: prediction.position[1] },
            'map', toFrame, transform);
          if (convertedGhost) ghost = convertedGhost;
        }
        scene.targets.push({
          trackId: object.track_id,
          className: object.class_name || 'object',
          confidence: Number(object.confidence) || 0,
          state: object.state || 'active',
          occluded: Boolean(object.occluded),
          outOfFov: Boolean(object.out_of_fov),
          moving: Boolean(object.moving),
          velocityState: object.vel_state || 'none',
          speedMps: Number(object.speed_mps) || 0,
          omitReason: object.omit_reason || '',
          ageMs: Number.isFinite(ageMs) ? ageMs : 0,
          sigmaM: Number(object.pred_residual_sigma_m) || 0,
          x: converted.x,
          y: converted.y,
          ghost,
          predicted: Boolean(ghost),
          decay: prediction ? prediction.decay : 1,
        });
      }
    }
  }
  return scene;
}

export function decodeCostmapRgba(snapshot) {
  if (!snapshot || snapshot.encoding !== 'raw_u8') return null;
  const width = Number(snapshot.width);
  const height = Number(snapshot.height);
  const payload = snapshot.payload;
  if (!(width > 0) || !(height > 0) || !payload ||
    payload.byteLength !== width * height) {
    return null;
  }
  const rgba = new Uint8ClampedArray(width * height * 4);
  for (let i = 0; i < width * height; i += 1) {
    const cost = payload[i];
    if (cost === 255) continue; // unknown: transparent
    if (cost === 0) {
      rgba[i * 4] = 40;
      rgba[i * 4 + 1] = 90;
      rgba[i * 4 + 2] = 80;
      rgba[i * 4 + 3] = 20;
      continue;
    }
    const t = Math.min(1, cost / 100);
    rgba[i * 4] = Math.round(255 * t);
    rgba[i * 4 + 1] = Math.round(255 * (1 - t));
    rgba[i * 4 + 2] = 40;
    rgba[i * 4 + 3] = 140 + Math.round(100 * t);
  }
  return { width, height, rgba };
}

function hslForTrack(trackId, className) {
  let hash = 0;
  const text = `${trackId}:${className}`;
  for (let i = 0; i < text.length; i += 1) {
    hash = (hash * 31 + text.charCodeAt(i)) >>> 0;
  }
  return `hsl(${hash % 360} 78% 62%)`;
}

function drawPolyline(ctx, viewport, points, { stroke, width = 2, dash = null, close = false } = {}) {
  if (!Array.isArray(points) || points.length < 2) return;
  ctx.save();
  ctx.beginPath();
  const first = worldToCanvas(viewport, points[0].x, points[0].y);
  ctx.moveTo(first.x, first.y);
  for (let i = 1; i < points.length; i += 1) {
    const point = worldToCanvas(viewport, points[i].x, points[i].y);
    ctx.lineTo(point.x, point.y);
  }
  if (close) ctx.closePath();
  ctx.lineWidth = width;
  ctx.strokeStyle = stroke;
  if (dash && typeof ctx.setLineDash === 'function') ctx.setLineDash(dash);
  ctx.stroke();
  if (typeof ctx.setLineDash === 'function') ctx.setLineDash([]);
  ctx.restore();
}

function drawMarker(ctx, x, y, radius, stroke, fill = null) {
  ctx.beginPath();
  ctx.arc(x, y, radius, 0, Math.PI * 2);
  if (fill) { ctx.fillStyle = fill; ctx.fill(); }
  ctx.strokeStyle = stroke;
  ctx.lineWidth = 1.5;
  ctx.stroke();
}

function drawArrow(ctx, x, y, yaw, size, color) {
  ctx.save();
  ctx.translate(x, y);
  ctx.rotate(-yaw);
  ctx.beginPath();
  ctx.moveTo(size, 0);
  ctx.lineTo(-size * 0.7, size * 0.65);
  ctx.lineTo(-size * 0.25, 0);
  ctx.lineTo(-size * 0.7, -size * 0.65);
  ctx.closePath();
  ctx.fillStyle = color;
  ctx.fill();
  ctx.strokeStyle = '#061016';
  ctx.lineWidth = 1;
  ctx.stroke();
  ctx.restore();
}

function placeLabel(ctx, text, x, y, color) {
  if (typeof ctx.fillText !== 'function') return;
  ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
  ctx.textBaseline = 'bottom';
  ctx.fillStyle = 'rgba(4, 10, 16, 0.72)';
  const width = typeof ctx.measureText === 'function' ?
    ctx.measureText(text).width + 6 : text.length * 7 + 6;
  ctx.fillRect(x - 2, y - 14, width, 14);
  ctx.fillStyle = color;
  ctx.fillText(text, x, y - 2);
}

// Draws one map canvas.  `image` is any CanvasImageSource (ImageBitmap for
// PNG maps, an offscreen canvas for raw_u8 costmaps).
export function drawMapScene(ctx, {
  width, height, snapshot, image, scene, placeholder = '等待地图快照…',
  showLabels = true, background = '#081016',
}) {
  if (!ctx || !(width > 0) || !(height > 0)) return null;
  ctx.clearRect(0, 0, width, height);
  ctx.fillStyle = background;
  ctx.fillRect(0, 0, width, height);
  const normalized = normalizeSnapshot(snapshot);
  if (!normalized || !image) {
    ctx.fillStyle = '#8fa4b5';
    ctx.font = '12px system-ui, sans-serif';
    ctx.textBaseline = 'middle';
    ctx.textAlign = 'center';
    ctx.fillText(placeholder, width / 2, height / 2);
    ctx.textAlign = 'left';
    return null;
  }
  const viewport = computeMapViewport(normalized, width, height);
  if (viewport.empty) return null;
  const rect = mapImageCanvasRect(viewport);
  ctx.save();
  ctx.globalAlpha = 0.92;
  ctx.drawImage(image, rect.x, rect.y, rect.width, rect.height);
  ctx.restore();
  ctx.strokeStyle = 'rgba(120, 160, 190, 0.35)';
  ctx.lineWidth = 1;
  ctx.strokeRect(rect.x + 0.5, rect.y + 0.5, rect.width - 1, rect.height - 1);

  if (scene) {
    if (scene.footprint.length >= 3) {
      const points = scene.footprint.map((point) => worldToCanvas(viewport, point.x, point.y));
      ctx.save();
      ctx.beginPath();
      ctx.moveTo(points[0].x, points[0].y);
      for (let i = 1; i < points.length; i += 1) ctx.lineTo(points[i].x, points[i].y);
      ctx.closePath();
      ctx.strokeStyle = 'rgba(85, 214, 168, 0.75)';
      ctx.fillStyle = 'rgba(85, 214, 168, 0.12)';
      ctx.lineWidth = 1.5;
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }
    drawPolyline(ctx, viewport, scene.path, { stroke: '#54c7ff', width: 2 });
    if (scene.waypoints.length > 0) {
      drawPolyline(ctx, viewport, scene.waypoints, {
        stroke: 'rgba(255, 198, 92, 0.65)', width: 1.5, dash: [5, 4],
      });
      scene.waypoints.forEach((point, index) => {
        const canvasPoint = worldToCanvas(viewport, point.x, point.y);
        const active = index === scene.currentIndex;
        drawMarker(ctx, canvasPoint.x, canvasPoint.y, active ? 7 : 5,
          active ? '#ffd166' : '#f2b84b', active ? 'rgba(255, 209, 102, 0.35)' : null);
        if (showLabels) {
          placeLabel(ctx, `${index}`, canvasPoint.x + 8, canvasPoint.y - 6, '#ffe3a3');
        }
      });
    }
    if (scene.goal) {
      const goal = worldToCanvas(viewport, scene.goal.x, scene.goal.y);
      drawMarker(ctx, goal.x, goal.y, 8, '#ff8a5c', 'rgba(255, 138, 92, 0.25)');
      drawArrow(ctx, goal.x, goal.y, scene.goal.yaw, 12, 'rgba(255, 138, 92, 0.8)');
      if (showLabels) placeLabel(ctx, 'goal', goal.x + 10, goal.y + 2, '#ffb48e');
    }
    if (scene.draft.length > 0) {
      drawPolyline(ctx, viewport, scene.draft, {
        stroke: 'rgba(213, 139, 255, 0.75)', width: 1.8, dash: [4, 4],
      });
      scene.draft.forEach((point, index) => {
        const canvasPoint = worldToCanvas(viewport, point.x, point.y);
        drawMarker(ctx, canvasPoint.x, canvasPoint.y, 6,
          '#d58bff', 'rgba(213, 139, 255, 0.28)');
        if (showLabels) {
          placeLabel(ctx, `${index + 1}`, canvasPoint.x + 8, canvasPoint.y - 4, '#e9c5ff');
        }
      });
    }
    for (const target of scene.targets) {
      const canvasPoint = worldToCanvas(viewport, target.x, target.y);
      const color = hslForTrack(target.trackId, target.className);
      if (target.ghost) {
        const ghost = worldToCanvas(viewport, target.ghost.x, target.ghost.y);
        drawPolyline(ctx, viewport, [
          { x: target.x, y: target.y }, { x: target.ghost.x, y: target.ghost.y },
        ], { stroke: 'rgba(255, 198, 92, 0.55)', width: 1.2, dash: [3, 3] });
        ctx.save();
        ctx.beginPath();
        ctx.arc(ghost.x, ghost.y, 4, 0, Math.PI * 2);
        ctx.strokeStyle = 'rgba(255, 198, 92, 0.85)';
        ctx.setLineDash?.([3, 3]);
        ctx.stroke();
        ctx.setLineDash?.([]);
        ctx.restore();
      }
      if (target.sigmaM > 0) {
        const radius = Math.max(3, target.sigmaM * viewport.scale);
        ctx.save();
        ctx.beginPath();
        ctx.arc(canvasPoint.x, canvasPoint.y, radius, 0, Math.PI * 2);
        ctx.strokeStyle = 'rgba(255, 255, 255, 0.22)';
        ctx.setLineDash?.([2, 3]);
        ctx.stroke();
        ctx.setLineDash?.([]);
        ctx.restore();
      }
      const dim = target.occluded || target.state !== 'active' || target.outOfFov;
      drawMarker(ctx, canvasPoint.x, canvasPoint.y, 5,
        dim ? 'rgba(160, 170, 180, 0.7)' : color,
        dim ? 'rgba(160, 170, 180, 0.25)' : color);
      if (showLabels) {
        placeLabel(ctx, `${target.className}#${target.trackId}`,
          canvasPoint.x + 8, canvasPoint.y - 4, color);
      }
    }
    if (scene.pose) {
      const pose = worldToCanvas(viewport, scene.pose.x, scene.pose.y);
      drawArrow(ctx, pose.x, pose.y, scene.pose.yaw, 9, '#55d6a8');
      if (showLabels) {
        ctx.fillStyle = '#a9f0d6';
        ctx.font = '10px ui-monospace, monospace';
        ctx.textBaseline = 'top';
        ctx.fillText('robot', pose.x + 10, pose.y + 6);
      }
    }
  }
  return viewport;
}
