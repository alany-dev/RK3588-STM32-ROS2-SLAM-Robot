import { test } from 'node:test';
import assert from 'node:assert/strict';
import { FrameMetaRingBuffer, rtpTimestampFromCaptureMonoNs } from './frame-meta-buffer.js';

function record(frameId, captureNs, rtp = rtpTimestampFromCaptureMonoNs(captureNs)) {
  return {
    type: 'frame_meta',
    frame_id: frameId,
    capture_ts_mono_ns: captureNs,
    rtp_timestamp: rtp,
  };
}

test('rtp timestamp mirrors the robot 90 kHz derivation including wrap', () => {
  assert.equal(rtpTimestampFromCaptureMonoNs(0), 0);
  assert.equal(rtpTimestampFromCaptureMonoNs(1_000_000_000), 90000);
  assert.equal(rtpTimestampFromCaptureMonoNs(10_500_000_000), 945000);
  assert.equal(rtpTimestampFromCaptureMonoNs(47_722_000_000_000), 12704);
});

test('keeps a bounded window and matches by rtp timestamp', () => {
  const buffer = new FrameMetaRingBuffer({ windowMs: 1000 });
  buffer.push(record(1, 1_000_000_000));
  buffer.push({ ...record(2, 1_500_000_000) });
  buffer.push(record(3, 2_000_000_000));
  assert.equal(buffer.size, 3);
  buffer.push(record(4, 2_500_000_000));
  assert.equal(buffer.size, 3);
  assert.equal(buffer.latest().frame_id, 4);
  assert.equal(
    buffer.findByRtpTimestamp(rtpTimestampFromCaptureMonoNs(1_000_000_000)),
    null);
  assert.equal(
    buffer.findByRtpTimestamp(rtpTimestampFromCaptureMonoNs(2_500_000_000)).frame_id,
    4);
  const third = buffer.findByCaptureTs(1_900_000_000);
  assert.equal(third.frame_id, 3);
  assert.equal(buffer.findByRtpTimestamp(third.rtp_timestamp + 3, 5).frame_id, 3);
  buffer.clear();
  assert.equal(buffer.size, 0);
  assert.equal(buffer.latest(), null);
});

test('matches across the 32-bit rtp wrap', () => {
  const buffer = new FrameMetaRingBuffer();
  buffer.push({
    type: 'frame_meta',
    frame_id: 10,
    capture_ts_mono_ns: 1_000_000_000,
    rtp_timestamp: 0xfffffff0,
  });
  buffer.push({
    type: 'frame_meta',
    frame_id: 11,
    capture_ts_mono_ns: 1_033_333_333,
    rtp_timestamp: 0x00000010,
  });
  assert.equal(buffer.findByRtpTimestamp(0xfffffff2, 5).frame_id, 10);
  assert.equal(buffer.findByRtpTimestamp(0x00000012, 5).frame_id, 11);
});

test('nearestByRtpTimestamp returns the closest record with its tick distance', () => {
  const buffer = new FrameMetaRingBuffer();
  assert.equal(buffer.nearestByRtpTimestamp(90000), null);
  buffer.push({
    type: 'frame_meta', frame_id: 1,
    capture_ts_mono_ns: 1_000_000_000, rtp_timestamp: 90000,
  });
  buffer.push({
    type: 'frame_meta', frame_id: 2,
    capture_ts_mono_ns: 1_033_333_333, rtp_timestamp: 93000,
  });
  const nearest = buffer.nearestByRtpTimestamp(92500);
  assert.equal(nearest.meta.frame_id, 2);
  assert.equal(nearest.deltaTicks, 500);
  const exact = buffer.nearestByRtpTimestamp(90000);
  assert.equal(exact.meta.frame_id, 1);
  assert.equal(exact.deltaTicks, 0);
});

test('rejects non frame_meta payloads', () => {
  const buffer = new FrameMetaRingBuffer();
  assert.equal(buffer.push({ type: 'media_state', rtp_timestamp: 1 }), false);
  assert.equal(buffer.push(null), false);
  assert.equal(buffer.size, 0);
});