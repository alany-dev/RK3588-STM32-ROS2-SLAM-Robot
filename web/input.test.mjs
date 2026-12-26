import { test } from 'node:test';
import assert from 'node:assert/strict';
import { DEFAULT_SPEED_CURVE, DirectMotionInput, SpeedCurve } from './input.js';

function fakeTarget() {
  const listeners = new Map();
  return {
    document: { activeElement: null },
    addEventListener(type, handler) {
      if (!listeners.has(type)) listeners.set(type, new Set());
      listeners.get(type).add(handler);
    },
    removeEventListener(type, handler) {
      listeners.get(type)?.delete(handler);
    },
    emit(type, event) {
      for (const handler of listeners.get(type) || []) handler(event);
    },
  };
}

test('speed curve samples the reference hold-duration points', () => {
  assert.equal(DEFAULT_SPEED_CURVE.sample(0), 0);
  assert.equal(DEFAULT_SPEED_CURVE.sample(150), 0.3);
  assert.ok(Math.abs(DEFAULT_SPEED_CURVE.sample(600) - 0.725) < 1e-9);
  assert.equal(DEFAULT_SPEED_CURVE.sample(5000), 1);
  const curve = new SpeedCurve([
    { elapsedMs: 10, magnitude: 0.2 },
    { elapsedMs: 0, magnitude: 0 },
  ]);
  assert.equal(curve.sample(-1), 0);
  assert.equal(curve.sample(5), 0.1);
});

test('keyboard ramps linear/steering and releases back to zero', () => {
  const target = fakeTarget();
  let now = 0;
  const input = new DirectMotionInput({
    target, isActive: () => true, now: () => now,
  });
  input.attach();
  let prevented = 0;
  target.emit('keydown', { code: 'KeyW', preventDefault: () => { prevented += 1; } });
  target.emit('keydown', { code: 'KeyD', preventDefault: () => {} });
  now = 600;
  const sample = input.sample();
  assert.ok(Math.abs(sample.linear - 0.725) < 1e-9);
  assert.ok(Math.abs(sample.steering + 0.725) < 1e-9);
  assert.equal(sample.angular, 0);
  assert.equal(sample.active, true);
  assert.equal(prevented, 1);
  target.emit('keyup', { code: 'KeyW', preventDefault: () => {} });
  target.emit('keyup', { code: 'KeyD', preventDefault: () => {} });
  assert.equal(input.sample().linear, 0);
  assert.equal(input.sample().steering, 0);
  // Arrow keys are equivalent and blur clears held keys.
  target.emit('keydown', { code: 'ArrowLeft', preventDefault: () => {} });
  now = 1000;
  assert.ok(input.sample().steering > 0.3);
  target.emit('blur', {});
  assert.equal(input.sample().steering, 0);
  input.detach();
});

test('joystick is proportional, clamped and combines with keys', () => {
  const target = fakeTarget();
  const input = new DirectMotionInput({ target, isActive: () => true, now: () => 0 });
  input.setJoystick(0.5, 1);
  let sample = input.sample();
  assert.equal(sample.linear, 1);
  assert.equal(sample.steering, 0.5);
  input.setJoystick(2, -2);
  sample = input.sample();
  assert.equal(sample.linear, -1);
  assert.equal(sample.steering, 1);
  input.setJoystick(0, 0);
  assert.equal(input.sample().active, false);
  input.reset();
  assert.equal(input.sample().linear, 0);
});

test('inactive input and focused form fields never capture motion keys', () => {
  const target = fakeTarget();
  const input = new DirectMotionInput({ target, isActive: () => false, now: () => 0 });
  input.attach();
  target.emit('keydown', { code: 'KeyW', preventDefault: () => assert.fail('should not prevent') });
  assert.equal(input.sample().linear, 0);
  input.detach();
  const activeTarget = fakeTarget();
  activeTarget.document.activeElement = { tagName: 'INPUT' };
  const activeInput = new DirectMotionInput({ target: activeTarget, isActive: () => true, now: () => 0 });
  activeInput.attach();
  activeTarget.emit('keydown', { code: 'KeyW', preventDefault: () => assert.fail('should not prevent') });
  assert.equal(activeInput.sample().linear, 0);
});
