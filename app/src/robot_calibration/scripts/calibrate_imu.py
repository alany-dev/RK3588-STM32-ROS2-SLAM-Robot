#!/usr/bin/env python3
"""MPU6050 IMU calibration for the AV calibration/debug mode (/robot_webrtc/av/imu_debug).

Two modes:
  static : robot stationary, collects N seconds -> gyro bias + noise, accel noise.
  sixpos : guided 6-orientation accelerometer calibration (bias + scale) and
           gyro bias; the tool tells you how to turn the module, no need to know
           the chip axes in advance.

Examples:
  ros2 run robot_calibration calibrate_imu.py --mode static --seconds 30 \
      --output ~/robot-calibration/imu_calibration.yaml
  ros2 run robot_calibration calibrate_imu.py --mode sixpos --seconds 2.5 \
      --output ~/robot-calibration/imu_calibration.yaml

Output YAML keys: gyro_bias_dps, gyro_noise_dps, accel_bias_mps2, accel_scale,
axis_rotation, rate_hz.  axis_rotation is preserved from an existing output
file if present; set it from calibrate_camera_imu.py afterwards.
"""
import argparse
import math
import os
import sys
import time

import numpy as np
import yaml

G = 9.80665


def load_existing(path):
    if path and os.path.isfile(path):
        try:
            return yaml.safe_load(open(path)) or {}
        except Exception:
            pass
    return {}


class ImuReader:
    def __init__(self, topic):
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import Imu

        self._rclpy = rclpy
        self._Imu = Imu
        rclpy.init()
        self.node = Node('calibrate_imu')
        self.samples = []
        self.stamps = []
        self.node.create_subscription(Imu, topic, self._cb, 200)

    def _cb(self, msg):
        g = msg.angular_velocity
        a = msg.linear_acceleration
        self.samples.append((
            [math.degrees(g.x), math.degrees(g.y), math.degrees(g.z)],
            [a.x, a.y, a.z]))
        self.stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self._rclpy.spin_once(self.node, timeout_sec=0.02)

    def take(self):
        out = self.samples
        self.samples = []
        return out

    def rate_hz(self):
        if len(self.stamps) < 2:
            return 0.0
        span = self.stamps[-1] - self.stamps[0]
        if span <= 0:
            return 0.0
        return (len(self.stamps) - 1) / span

    def close(self):
        self.node.destroy_node()
        self._rclpy.shutdown()


def stats(samples):
    gyro = np.array([s[0] for s in samples])
    accel = np.array([s[1] for s in samples])
    return gyro, accel


def write_yaml(path, data):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    print(f'wrote {path}')


def mode_static(reader, args):
    prev = load_existing(args.output)
    print(f'keep the module still for {args.seconds:.0f} s ...')
    reader.take()
    reader.spin_for(args.seconds)
    samples = reader.take()
    if len(samples) < 50:
        print(f'ERROR: only {len(samples)} IMU samples received; check {args.topic} topic')
        return False
    gyro, accel = stats(samples)
    bias = gyro.mean(axis=0)
    data = {
        'gyro_bias_dps': [float(v) for v in bias],
        'gyro_noise_dps': [float(v) for v in gyro.std(axis=0)],
        'accel_bias_mps2': prev.get('accel_bias_mps2', [0.0, 0.0, 0.0]),
        'accel_scale': prev.get('accel_scale', [1.0, 1.0, 1.0]),
        'axis_rotation': prev.get('axis_rotation', [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]),
        'accel_mean_mps2': [float(v) for v in accel.mean(axis=0)],
        'accel_noise_mps2': [float(v) for v in accel.std(axis=0)],
        'accel_norm_mean_mps2': float(np.linalg.norm(accel.mean(axis=0))),
        'mode': 'static',
        'samples': len(samples),
        'rate_hz': float(reader.rate_hz()),
    }
    print(f'gyro bias (dps): {bias[0]:.4f} {bias[1]:.4f} {bias[2]:.4f}')
    print(f'gyro noise std (dps): {gyro.std(axis=0)}')
    print(f'accel mean (m/s2): {accel.mean(axis=0)} norm={np.linalg.norm(accel.mean(axis=0)):.3f}')
    print(f'sample rate: {data["rate_hz"]:.1f} Hz')
    write_yaml(args.output, data)
    return True


def mode_sixpos(reader, args):
    prev = load_existing(args.output)
    labels = [('X', 0), ('Y', 1), ('Z', 2)]
    results = {}
    gyro_all = []
    for sign in (1, -1):
        for name, axis in labels:
            print(f'\n>>> Turn the module so the {name} axis reads {sign * G:+.1f} m/s2 '
                  f'(currently {reader.samples[-1][1] if reader.samples else "waiting"}) ...')
            stable_since = None
            t0 = time.time()
            while time.time() - t0 < args.wait_timeout:
                reader.spin_for(0.05)
                if not reader.samples:
                    continue
                a = np.array(reader.samples[-1][1])
                ok = abs(a[axis]) > 0.85 * np.linalg.norm(a) and np.sign(a[axis]) == sign
                if ok:
                    if stable_since is None:
                        stable_since = time.time()
                    elif time.time() - stable_since >= 0.4:
                        break
                else:
                    stable_since = None
            else:
                print(f'ERROR: timed out waiting for {name} {sign * G:+.1f}; aborting')
                return False
            reader.take()
            reader.spin_for(args.seconds)
            samples = reader.take()
            if len(samples) < 30:
                print('ERROR: not enough IMU samples during recording')
                return False
            gyro, accel = stats(samples)
            results[(axis, sign)] = accel.mean(axis=0)
            gyro_all.append(gyro)
            print(f'    recorded {len(samples)} samples, accel mean = {accel.mean(axis=0)}')
    gyro = np.vstack(gyro_all)
    bias = gyro.mean(axis=0)
    scale, bias_acc = np.ones(3), np.zeros(3)
    for name, axis in labels:
        vp = results[(axis, 1)][axis]
        vm = results[(axis, -1)][axis]
        s = (vp - vm) / (2 * G)
        b = (vp + vm) / 2
        if s <= 0.2 or s > 3.0:
            print(f'WARNING: axis {name} scale {s:.3f} looks wrong; check orientations')
        scale[axis] = 1.0 / s
        bias_acc[axis] = b / s
    data = {
        'gyro_bias_dps': [float(v) for v in bias],
        'gyro_noise_dps': [float(v) for v in gyro.std(axis=0)],
        'accel_bias_mps2': [float(v) for v in bias_acc],
        'accel_scale': [float(v) for v in scale],
        'axis_rotation': prev.get('axis_rotation', [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]),
        'mode': 'sixpos',
        'gyro_samples': len(gyro),
        'rate_hz': float(reader.rate_hz()),
    }
    print('\n--- results ---')
    print(f'gyro bias (dps): {bias[0]:.4f} {bias[1]:.4f} {bias[2]:.4f}')
    print(f'accel scale: {scale}')
    print(f'accel bias (m/s2): {bias_acc}')
    write_yaml(args.output, data)
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=['static', 'sixpos'], default='static')
    ap.add_argument('--topic', default='/robot_webrtc/av/imu_debug')
    ap.add_argument('--seconds', type=float, default=30.0)
    ap.add_argument('--wait-timeout', type=float, default=60.0)
    ap.add_argument('--output', default=os.path.expanduser('~/robot-calibration/imu_calibration.yaml'))
    args = ap.parse_args()
    reader = ImuReader(args.topic)
    try:
        ok = mode_static(reader, args) if args.mode == 'static' else mode_sixpos(reader, args)
    finally:
        reader.close()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
