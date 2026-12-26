import { test } from 'node:test';
import assert from 'node:assert/strict';
import {
  MAP_FRAME_MAGIC, MAP_PROTOCOL_VERSION, MapSnapshotAssembler,
  buildMapChunkEnvelope, buildMapSnapshotChunks, parseMapChunk,
} from './map-snapshot.js';

function meta(overrides = {}) {
  return {
    schema_version: MAP_PROTOCOL_VERSION,
    msg_id: 1,
    version: 1,
    kind: 'global',
    frame_id: 'map',
    width: 4,
    height: 3,
    resolution: 0.05,
    origin_x: -1.5,
    origin_y: -2,
    encoding: 'png',
    total_size: 5,
    chunk_index: 0,
    chunk_count: 1,
    ...overrides,
  };
}

function chunk(metaOverrides, payload = [1, 2, 3, 4, 5]) {
  return buildMapChunkEnvelope(meta(metaOverrides), new Uint8Array(payload));
}

test('parses the binary envelope and rejects malformed frames', () => {
  const bytes = chunk({}, [9, 8, 7]);
  const parsed = parseMapChunk(bytes);
  assert.equal(parsed.ok, true);
  assert.equal(parsed.chunk.kind, 'global');
  assert.equal(parsed.chunk.width, 4);
  assert.equal(parsed.chunk.resolution, 0.05);
  assert.equal(parsed.chunk.originX, -1.5);
  assert.deepEqual([...parsed.chunk.payload], [9, 8, 7]);
  assert.equal(parsed.chunk.mapToOdom.valid, false);
  const badMagic = bytes.slice();
  new DataView(badMagic.buffer).setUint32(4, MAP_FRAME_MAGIC + 1, true);
  assert.deepEqual(parseMapChunk(badMagic), { ok: false, reason: 'bad_magic' });
  assert.equal(parseMapChunk(bytes.subarray(0, 8)).reason, 'frame_too_short');
  assert.equal(parseMapChunk(bytes.subarray(1)).reason, 'length_prefix_mismatch');
  const truncated = bytes.slice(0, 16);
  new DataView(truncated.buffer).setUint32(0, truncated.byteLength - 4, true);
  assert.equal(parseMapChunk(truncated).ok, false);
});

test('validates metadata and local map_to_odom', () => {
  assert.equal(parseMapChunk(chunk({ schema_version: 2 })).reason, 'unsupported_schema_version');
  assert.equal(parseMapChunk(chunk({ kind: 'costmap' })).reason, 'invalid_kind');
  assert.equal(parseMapChunk(chunk({ encoding: 'jpeg' })).reason, 'invalid_encoding');
  assert.equal(parseMapChunk(chunk({ width: 0 })).reason, 'invalid_dimensions');
  assert.equal(parseMapChunk(chunk({ resolution: 0 })).reason, 'invalid_geometry');
  assert.equal(parseMapChunk(chunk({ chunk_index: 2, chunk_count: 2 })).reason, 'invalid_chunk_index');
  assert.equal(parseMapChunk(chunk({ total_size: 1 }, [1, 2])).reason, 'invalid_payload_length');
  assert.equal(parseMapChunk(chunk({ kind: 'local' })).reason, 'local_missing_map_to_odom');
  const local = parseMapChunk(chunk({
    kind: 'local', encoding: 'raw_u8', frame_id: 'odom',
    map_to_odom: { x: 0.5, y: -0.25, yaw: 0.3, valid: true },
  }));
  assert.equal(local.ok, true);
  assert.equal(local.chunk.frameId, 'odom');
  assert.deepEqual(local.chunk.mapToOdom, { x: 0.5, y: -0.25, yaw: 0.3, valid: true });
});

test('reassembles out-of-order chunks and ignores identical duplicates', () => {
  const assembler = new MapSnapshotAssembler();
  const payload = [10, 20, 30, 40, 50, 60];
  const chunks = buildMapSnapshotChunks({
    msgId: 7, version: 3, kind: 'global', frameId: 'map', width: 3, height: 2,
    resolution: 0.1, originX: 0, originY: 0, encoding: 'png', payload,
    maxChunkBytes: 1024,
  });
  // Force multiple chunks by hand so reassembly order is independent of the
  // helper's 32 KB default.
  const parts = [
    chunk({ msg_id: 7, version: 3, total_size: 6, chunk_index: 0, chunk_count: 3 }, [10, 20]),
    chunk({ msg_id: 7, version: 3, total_size: 6, chunk_index: 1, chunk_count: 3 }, [30, 40]),
    chunk({ msg_id: 7, version: 3, total_size: 6, chunk_index: 2, chunk_count: 3 }, [50, 60]),
  ];
  assert.equal(assembler.accept(parts[2]).status, 'need_more');
  assert.equal(assembler.accept(parts[0]).status, 'need_more');
  assert.equal(assembler.accept(parts[0]).status, 'need_more');
  assert.equal(assembler.has('global'), false);
  const done = assembler.accept(parts[1]);
  assert.equal(done.status, 'complete');
  assert.equal(done.snapshot.version, 3);
  assert.equal(done.snapshot.msgId, 7);
  assert.deepEqual([...done.snapshot.payload], payload);
  assert.equal(assembler.has('global'), true);
  assert.equal(assembler.version('global'), 3);
  assert.equal(assembler.snapshot('global').width, 4);
  assert.equal(chunks.length > 0, true);
});

test('drops stale versions and supersedes incomplete transfers', () => {
  const assembler = new MapSnapshotAssembler();
  assert.equal(assembler.accept(chunk({ version: 1, msg_id: 1 })).status, 'complete');
  assert.equal(assembler.accept(chunk({ version: 1, msg_id: 1 })).status, 'stale');
  assert.equal(assembler.accept(chunk({ version: 0, msg_id: 0 })).status, 'stale');
  // Incomplete v2 transfer is replaced by a newer v3 snapshot.
  assert.equal(assembler.accept(chunk({
    version: 2, msg_id: 2, total_size: 4, chunk_index: 0, chunk_count: 2,
  }, [1, 2])).status, 'need_more');
  assert.equal(assembler.accept(chunk({
    version: 3, msg_id: 3, total_size: 3, chunk_index: 0, chunk_count: 2,
  }, [7])).status, 'need_more');
  assert.equal(assembler.accept(chunk({
    version: 2, msg_id: 2, total_size: 4, chunk_index: 1, chunk_count: 2,
  }, [3, 4])).status, 'stale');
  const complete = assembler.accept(chunk({
    version: 3, msg_id: 3, total_size: 3, chunk_index: 1, chunk_count: 2,
  }, [8, 9]));
  assert.equal(complete.status, 'complete');
  assert.deepEqual([...complete.snapshot.payload], [7, 8, 9]);
});

test('rejects conflicting chunks, metadata mismatches and overruns', () => {
  const assembler = new MapSnapshotAssembler();
  assert.equal(assembler.accept(chunk({
    version: 1, msg_id: 1, total_size: 6, chunk_index: 0, chunk_count: 2,
  }, [1, 2, 3])).status, 'need_more');
  assert.equal(assembler.accept(chunk({
    version: 1, msg_id: 1, total_size: 6, chunk_index: 0, chunk_count: 2,
  }, [9, 9, 9])).reason, 'conflicting_duplicate_chunk');
  assert.equal(assembler.accept(chunk({
    version: 1, msg_id: 1, total_size: 6, chunk_index: 1, chunk_count: 2, width: 99,
  }, [4, 5, 6])).reason, 'metadata_mismatch');
  assert.equal(assembler.accept(chunk({
    version: 1, msg_id: 1, total_size: 5, chunk_index: 1, chunk_count: 2,
  }, [4, 5, 6])).reason, 'metadata_mismatch');
  // A fresh transfer whose total_size cannot be met is rejected at the end.
  const second = new MapSnapshotAssembler();
  assert.equal(second.accept(chunk({
    version: 1, msg_id: 1, total_size: 6, chunk_index: 0, chunk_count: 2,
  }, [1, 2])).status, 'need_more');
  assert.equal(second.accept(chunk({
    version: 1, msg_id: 1, total_size: 6, chunk_index: 1, chunk_count: 2,
  }, [3, 4])).reason, 'payload_size_mismatch');
  second.reset();
  assert.equal(second.has('global'), false);
});

test('local snapshots keep their own transfer state', () => {
  const localMeta = {
    kind: 'local', frame_id: 'odom', encoding: 'raw_u8',
    map_to_odom: { x: 0.1, y: 0.2, yaw: 0.3, valid: true },
  };
  assert.equal(parseMapChunk(chunk({ ...localMeta, map_to_odom: undefined })).reason, 'local_missing_map_to_odom');
  const a = new MapSnapshotAssembler();
  assert.equal(a.accept(chunk({ ...localMeta, version: 1, msg_id: 1, total_size: 2 }, [1, 2])).status, 'complete');
  assert.equal(a.accept(chunk({ version: 1, msg_id: 2, total_size: 2 }, [3, 4])).status, 'complete');
  assert.equal(a.has('local'), true);
  assert.equal(a.has('global'), true);
  assert.equal(a.version('local'), 1);
});
