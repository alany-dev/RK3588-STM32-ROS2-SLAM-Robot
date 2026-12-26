// Parser and reassembler for the reliable `telemetry-map` DataChannel (ticket 14).
// Wire format (all integers little-endian):
//   u32 total_len | u32 magic(0x524D4150 "RMAP") | u32 json_len |
//   u8 json[json_len] | u8 payload[]
// The metadata JSON identifies a versioned snapshot (`msg_id`, `version`,
// `kind` global|local) and carries its chunk index/count.  The browser keeps
// per-kind pending transfers, drops stale/duplicate chunks and commits a
// complete payload atomically, mirroring MapSnapshotAssembler on the Data node.

export const MAP_FRAME_MAGIC = 0x524D4150;
export const MAP_PROTOCOL_VERSION = 1;
export const MAP_MAX_CHUNK_COUNT = 4096;
export const MAP_MAX_PAYLOAD_BYTES = 16 * 1024 * 1024;

function isFiniteNumber(value) {
  return typeof value === 'number' && Number.isFinite(value);
}

function isInteger(value) {
  return typeof value === 'number' && Number.isFinite(value) &&
    Math.floor(value) === value;
}

function parseChunkFields(meta, maxPayloadBytes) {
  if (!meta || typeof meta !== 'object') return { ok: false, reason: 'metadata_not_object' };
  if (meta.schema_version !== MAP_PROTOCOL_VERSION) {
    return { ok: false, reason: 'unsupported_schema_version' };
  }
  if (!isInteger(meta.msg_id) || meta.msg_id < 0 ||
    !isInteger(meta.version) || meta.version < 0) {
    return { ok: false, reason: 'missing_msg_id_or_version' };
  }
  if (meta.kind !== 'global' && meta.kind !== 'local') {
    return { ok: false, reason: 'invalid_kind' };
  }
  if (typeof meta.frame_id !== 'string' || meta.frame_id.length === 0 ||
    meta.frame_id.length > 64) {
    return { ok: false, reason: 'invalid_frame_id' };
  }
  if (meta.encoding !== 'png' && meta.encoding !== 'raw_u8') {
    return { ok: false, reason: 'invalid_encoding' };
  }
  if (!isInteger(meta.width) || meta.width <= 0 || meta.width > 8192 ||
    !isInteger(meta.height) || meta.height <= 0 || meta.height > 8192) {
    return { ok: false, reason: 'invalid_dimensions' };
  }
  if (!isFiniteNumber(meta.resolution) || meta.resolution <= 0 ||
    !isFiniteNumber(meta.origin_x) || !isFiniteNumber(meta.origin_y)) {
    return { ok: false, reason: 'invalid_geometry' };
  }
  if (!isInteger(meta.total_size) || meta.total_size <= 0 ||
    meta.total_size > maxPayloadBytes) {
    return { ok: false, reason: 'invalid_total_size' };
  }
  if (!isInteger(meta.chunk_count) || meta.chunk_count <= 0 ||
    meta.chunk_count > MAP_MAX_CHUNK_COUNT) {
    return { ok: false, reason: 'invalid_chunk_count' };
  }
  if (!isInteger(meta.chunk_index) || meta.chunk_index < 0 ||
    meta.chunk_index >= meta.chunk_count) {
    return { ok: false, reason: 'invalid_chunk_index' };
  }
  let mapToOdom = { x: 0, y: 0, yaw: 0, valid: false };
  if (meta.kind === 'local') {
    const raw = meta.map_to_odom;
    if (!raw || typeof raw !== 'object') {
      return { ok: false, reason: 'local_missing_map_to_odom' };
    }
    if (!isFiniteNumber(raw.x) || !isFiniteNumber(raw.y) || !isFiniteNumber(raw.yaw)) {
      return { ok: false, reason: 'invalid_map_to_odom' };
    }
    mapToOdom = {
      x: raw.x, y: raw.y, yaw: raw.yaw, valid: raw.valid === true,
    };
  }
  return {
    ok: true,
    meta: {
      msgId: meta.msg_id,
      version: meta.version,
      kind: meta.kind,
      frameId: meta.frame_id,
      width: meta.width,
      height: meta.height,
      resolution: meta.resolution,
      originX: meta.origin_x,
      originY: meta.origin_y,
      encoding: meta.encoding,
      totalSize: meta.total_size,
      chunkIndex: meta.chunk_index,
      chunkCount: meta.chunk_count,
      mapToOdom,
    },
  };
}

export function parseMapChunk(input, { maxPayloadBytes = MAP_MAX_PAYLOAD_BYTES } = {}) {
  const bytes = input instanceof Uint8Array ? input :
    (input instanceof ArrayBuffer ? new Uint8Array(input) : null);
  if (!bytes || bytes.byteLength < 12) {
    return { ok: false, reason: 'frame_too_short' };
  }
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const totalLen = view.getUint32(0, true);
  if (totalLen + 4 !== bytes.byteLength) {
    return { ok: false, reason: 'length_prefix_mismatch' };
  }
  if (view.getUint32(4, true) !== MAP_FRAME_MAGIC) {
    return { ok: false, reason: 'bad_magic' };
  }
  const jsonLen = view.getUint32(8, true);
  if (jsonLen + 12 > bytes.byteLength) {
    return { ok: false, reason: 'metadata_length_out_of_range' };
  }
  const decoder = new TextDecoder();
  let meta;
  try {
    meta = JSON.parse(decoder.decode(bytes.subarray(12, 12 + jsonLen)));
  } catch (error) {
    return { ok: false, reason: 'metadata_json_invalid' };
  }
  const parsed = parseChunkFields(meta, maxPayloadBytes);
  if (!parsed.ok) return parsed;
  const payload = bytes.subarray(12 + jsonLen);
  if (payload.byteLength === 0 || payload.byteLength > parsed.meta.totalSize) {
    return { ok: false, reason: 'invalid_payload_length' };
  }
  return { ok: true, chunk: { ...parsed.meta, payload: payload.slice() } };
}

function samePendingMetadata(chunk, pending) {
  return chunk.msgId === pending.msgId && chunk.version === pending.version &&
    chunk.kind === pending.kind && chunk.frameId === pending.frameId &&
    chunk.width === pending.width && chunk.height === pending.height &&
    chunk.resolution === pending.resolution &&
    chunk.originX === pending.originX && chunk.originY === pending.originY &&
    chunk.encoding === pending.encoding &&
    chunk.totalSize === pending.totalSize &&
    chunk.chunkCount === pending.chunkCount &&
    chunk.mapToOdom.x === pending.mapToOdom.x &&
    chunk.mapToOdom.y === pending.mapToOdom.y &&
    chunk.mapToOdom.yaw === pending.mapToOdom.yaw &&
    chunk.mapToOdom.valid === pending.mapToOdom.valid;
}

function sameBytes(left, right) {
  if (left.byteLength !== right.byteLength) return false;
  for (let i = 0; i < left.byteLength; i += 1) {
    if (left[i] !== right[i]) return false;
  }
  return true;
}

function startPending(state, chunk) {
  state.pending = {
    active: true,
    msgId: chunk.msgId,
    version: chunk.version,
    kind: chunk.kind,
    frameId: chunk.frameId,
    encoding: chunk.encoding,
    width: chunk.width,
    height: chunk.height,
    chunkCount: chunk.chunkCount,
    totalSize: chunk.totalSize,
    resolution: chunk.resolution,
    originX: chunk.originX,
    originY: chunk.originY,
    mapToOdom: { ...chunk.mapToOdom },
    chunks: new Array(chunk.chunkCount),
    received: new Array(chunk.chunkCount).fill(false),
    receivedCount: 0,
    receivedBytes: 0,
  };
}

export class MapSnapshotAssembler {
  constructor({ maxPayloadBytes = MAP_MAX_PAYLOAD_BYTES } = {}) {
    this.maxPayloadBytes = maxPayloadBytes;
    this.states = new Map();
    this.stats = {
      accepted: 0, complete: 0, stale: 0, rejected: 0, needMore: 0,
      lastReason: '',
    };
  }

  #stateFor(kind) {
    if (!this.states.has(kind)) {
      this.states.set(kind, {
        hasSnapshot: false, version: 0, msgId: 0, snapshot: null,
        pending: { active: false },
      });
    }
    return this.states.get(kind);
  }

  accept(input) {
    const parsed = parseMapChunk(input, { maxPayloadBytes: this.maxPayloadBytes });
    if (!parsed.ok) {
      this.stats.rejected += 1;
      this.stats.lastReason = parsed.reason;
      return { status: 'rejected', reason: parsed.reason };
    }
    const chunk = parsed.chunk;
    this.stats.accepted += 1;
    const state = this.#stateFor(chunk.kind);
    if (state.hasSnapshot) {
      if (chunk.version <= state.version) {
        this.stats.stale += 1;
        this.stats.lastReason = 'stale_version';
        return { status: 'stale', reason: 'stale_version', kind: chunk.kind };
      }
    }
    if (state.pending.active) {
      if (chunk.version < state.pending.version) {
        this.stats.stale += 1;
        return { status: 'stale', reason: 'older_than_pending', kind: chunk.kind };
      }
      if (chunk.version === state.pending.version) {
        if (chunk.msgId !== state.pending.msgId) {
          this.stats.stale += 1;
          return { status: 'stale', reason: 'msg_id_mismatch', kind: chunk.kind };
        }
      } else {
        startPending(state, chunk);
      }
    } else {
      startPending(state, chunk);
    }
    const pending = state.pending;
    if (!samePendingMetadata(chunk, pending)) {
      this.stats.rejected += 1;
      this.stats.lastReason = 'metadata_mismatch';
      return { status: 'rejected', reason: 'metadata_mismatch', kind: chunk.kind };
    }
    if (chunk.chunkIndex >= pending.chunks.length) {
      this.stats.rejected += 1;
      return { status: 'rejected', reason: 'chunk_index_out_of_range', kind: chunk.kind };
    }
    if (pending.received[chunk.chunkIndex]) {
      if (sameBytes(pending.chunks[chunk.chunkIndex], chunk.payload)) {
        this.stats.needMore += 1;
        return { status: 'need_more', reason: 'duplicate_chunk', kind: chunk.kind };
      }
      this.stats.rejected += 1;
      return { status: 'rejected', reason: 'conflicting_duplicate_chunk', kind: chunk.kind };
    }
    if (pending.receivedBytes + chunk.payload.byteLength > pending.totalSize) {
      state.pending = { active: false };
      this.stats.rejected += 1;
      return { status: 'rejected', reason: 'payload_overrun', kind: chunk.kind };
    }
    pending.chunks[chunk.chunkIndex] = chunk.payload;
    pending.received[chunk.chunkIndex] = true;
    pending.receivedCount += 1;
    pending.receivedBytes += chunk.payload.byteLength;
    if (pending.receivedCount < pending.chunkCount) {
      this.stats.needMore += 1;
      return { status: 'need_more', kind: chunk.kind };
    }
    if (pending.receivedBytes !== pending.totalSize) {
      state.pending = { active: false };
      this.stats.rejected += 1;
      return { status: 'rejected', reason: 'payload_size_mismatch', kind: chunk.kind };
    }
    const payload = new Uint8Array(pending.totalSize);
    let offset = 0;
    for (const part of pending.chunks) {
      payload.set(part, offset);
      offset += part.byteLength;
    }
    const snapshot = {
      msgId: pending.msgId,
      version: pending.version,
      kind: pending.kind,
      frameId: pending.frameId,
      width: pending.width,
      height: pending.height,
      resolution: pending.resolution,
      originX: pending.originX,
      originY: pending.originY,
      encoding: pending.encoding,
      mapToOdom: { ...pending.mapToOdom },
      payload,
      receivedAtMs: 0,
    };
    state.snapshot = snapshot;
    state.version = pending.version;
    state.msgId = pending.msgId;
    state.hasSnapshot = true;
    state.pending = { active: false };
    this.stats.complete += 1;
    return { status: 'complete', snapshot, kind: snapshot.kind };
  }

  has(kind) {
    const state = this.states.get(kind);
    return Boolean(state && state.hasSnapshot);
  }

  version(kind) {
    const state = this.states.get(kind);
    return state ? state.version : 0;
  }

  snapshot(kind) {
    const state = this.states.get(kind);
    return state && state.hasSnapshot ? state.snapshot : null;
  }

  reset() {
    this.states.clear();
    this.stats = {
      accepted: 0, complete: 0, stale: 0, rejected: 0, needMore: 0,
      lastReason: '',
    };
  }
}

// Serializes one chunk envelope.  Used by browser tests and fixture tooling to
// exercise the same wire format the Data node's serialize_map_chunks emits.
export function buildMapChunkEnvelope(meta, payload) {
  const jsonBytes = new TextEncoder().encode(JSON.stringify(meta));
  const payloadBytes = payload instanceof Uint8Array ? payload : new Uint8Array(payload);
  const totalLen = 8 + jsonBytes.byteLength + payloadBytes.byteLength;
  const out = new Uint8Array(4 + totalLen);
  const view = new DataView(out.buffer);
  view.setUint32(0, totalLen, true);
  view.setUint32(4, MAP_FRAME_MAGIC, true);
  view.setUint32(8, jsonBytes.byteLength, true);
  out.set(jsonBytes, 12);
  out.set(payloadBytes, 12 + jsonBytes.byteLength);
  return out;
}

// Splits a payload into the same chunk layout as the Data node (metadata JSON
// repeated per chunk, <=32 KB frames, payload per chunk = limit - 512 - 12).
export function buildMapSnapshotChunks({
  msgId, version, kind, frameId, width, height, resolution, originX, originY,
  encoding, mapToOdom, payload, maxChunkBytes = 32 * 1024,
}) {
  const limit = Math.max(1024, maxChunkBytes);
  const perChunk = limit - 512 - 12;
  const bytes = payload instanceof Uint8Array ? payload : new Uint8Array(payload);
  const chunkCount = Math.ceil(bytes.byteLength / perChunk);
  const chunks = [];
  for (let index = 0; index < chunkCount; index += 1) {
    const start = index * perChunk;
    const slice = bytes.slice(start, Math.min(bytes.byteLength, start + perChunk));
    const meta = {
      schema_version: MAP_PROTOCOL_VERSION,
      msg_id: msgId,
      version,
      kind,
      frame_id: frameId,
      width,
      height,
      resolution,
      origin_x: originX,
      origin_y: originY,
      encoding,
      total_size: bytes.byteLength,
      chunk_index: index,
      chunk_count: chunkCount,
      ...(kind === 'local' ? {
        map_to_odom: {
          x: mapToOdom?.x ?? 0,
          y: mapToOdom?.y ?? 0,
          yaw: mapToOdom?.yaw ?? 0,
          valid: Boolean(mapToOdom?.valid),
        },
      } : {}),
    };
    chunks.push(buildMapChunkEnvelope(meta, slice));
  }
  return chunks;
}
