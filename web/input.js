// Normalized direct-motion input helpers adapted from the reference console
// (control_curves.js / keyboard_controller.js / virtual_joystick_controller.js)
// to the ticket 13 motion contract: forward -> linear, left/right -> steering.
// The arbiter derives an Ackermann twist from linear + steering; `angular` is
// intentionally left at zero.

export class SpeedCurve {
  constructor(points) {
    this.points = (points || []).slice().sort((a, b) => a.t - b.t);
  }

  sample(ms) {
    if (this.points.length === 0) return 0;
    if (ms <= this.points[0].t) return this.points[0].v;
    for (let index = 1; index < this.points.length; index += 1) {
      const previous = this.points[index - 1];
      const current = this.points[index];
      if (ms <= current.t) {
        const span = current.t - previous.t;
        const ratio = span > 0 ? (ms - previous.t) / span : 1;
        return previous.v + ratio * (current.v - previous.v);
      }
    }
    return this.points[this.points.length - 1].v;
  }
}

export const DEFAULT_SPEED_CURVE = new SpeedCurve([
  { t: 0, v: 0 },
  { t: 150, v: 0.3 },
  { t: 400, v: 0.6 },
  { t: 800, v: 0.85 },
  { t: 1200, v: 1 },
]);

export const FORWARD_KEYS = ['KeyW', 'ArrowUp'];
export const BACKWARD_KEYS = ['KeyS', 'ArrowDown'];
export const LEFT_KEYS = ['KeyA', 'ArrowLeft'];
export const RIGHT_KEYS = ['KeyD', 'ArrowRight'];

const MOTION_KEY_SET = new Set([
  ...FORWARD_KEYS, ...BACKWARD_KEYS, ...LEFT_KEYS, ...RIGHT_KEYS,
]);

function clamp(value, minimum = -1, maximum = 1) {
  const number = Number(value);
  if (!Number.isFinite(number)) return 0;
  return Math.max(minimum, Math.min(maximum, number));
}

export class DirectMotionInput {
  constructor({
    target = globalThis.window,
    isActive = () => true,
    now = () => globalThis.performance?.now?.() ?? Date.now(),
    curve = DEFAULT_SPEED_CURVE,
  } = {}) {
    this.target = target;
    this.isActive = isActive;
    this.now = now;
    this.curve = curve;
    this.keys = new Map();
    this.joystick = { x: 0, y: 0, active: false };
    this.attached = false;
    this.handleKeyDown = (event) => this.#onKeyDown(event);
    this.handleKeyUp = (event) => this.#onKeyUp(event);
    this.handleBlur = () => this.reset();
  }

  attach() {
    if (this.attached || !this.target?.addEventListener) return;
    this.attached = true;
    this.target.addEventListener('keydown', this.handleKeyDown);
    this.target.addEventListener('keyup', this.handleKeyUp);
    this.target.addEventListener('blur', this.handleBlur);
  }

  detach() {
    if (!this.attached) return;
    this.attached = false;
    this.target.removeEventListener('keydown', this.handleKeyDown);
    this.target.removeEventListener('keyup', this.handleKeyUp);
    this.target.removeEventListener('blur', this.handleBlur);
  }

  #onKeyDown(event) {
    if (!this.isActive()) return;
    const tag = this.target?.document?.activeElement?.tagName;
    if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return;
    if (!MOTION_KEY_SET.has(event.code)) return;
    event.preventDefault?.();
    if (!this.keys.has(event.code)) this.keys.set(event.code, this.now());
  }

  #onKeyUp(event) {
    if (!this.keys.has(event.code)) return;
    event.preventDefault?.();
    this.keys.delete(event.code);
  }

  setJoystick(x, y) {
    const nx = clamp(x);
    const ny = clamp(y);
    this.joystick = {
      x: nx,
      y: ny,
      active: Math.abs(nx) > 0.01 || Math.abs(ny) > 0.01,
    };
  }

  reset() {
    this.keys.clear();
    this.joystick = { x: 0, y: 0, active: false };
  }

  #keyAxis(now) {
    const valueFor = (codes, sign) => {
      let magnitude = 0;
      for (const code of codes) {
        const since = this.keys.get(code);
        if (since !== undefined) {
          magnitude = Math.max(magnitude, this.curve.sample(now - since));
        }
      }
      return sign * magnitude;
    };
    const forward = valueFor(FORWARD_KEYS, 1);
    const backward = valueFor(BACKWARD_KEYS, -1);
    const left = valueFor(LEFT_KEYS, 1);
    const right = valueFor(RIGHT_KEYS, -1);
    return { linear: forward + backward, steering: left + right };
  }

  sample() {
    const keys = this.#keyAxis(this.now());
    let linear = keys.linear;
    let steering = keys.steering;
    if (this.joystick.active) {
      linear += this.joystick.y;
      steering += this.joystick.x;
    }
    linear = clamp(linear);
    steering = clamp(steering);
    return {
      linear,
      steering,
      angular: 0,
      gimbalPan: 0,
      gimbalTilt: 0,
      active: Math.abs(linear) > 0.001 || Math.abs(steering) > 0.001,
    };
  }
}
