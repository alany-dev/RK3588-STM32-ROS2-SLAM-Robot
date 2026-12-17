#!/usr/bin/env python3
"""Camera-IMU time offset and rotation calibration from a rosbag2 recording.

Record while holding the module in front of the checkerboard and rotating it
smoothly around all three axes (10-20 s):

  ros2 bag record /image_raw /camera_info /imu -o ~/robot-calibration/cam_imu_bag

Then:

  ros2 run robot_camera calibrate_camera_imu.py \
      --bag ~/robot-calibration/cam_imu_bag \
      --camera-info ~/robot-calibration/camera_info.yaml \
      --output ~/robot-calibration/camera_imu.yaml

Output YAML:
  time_offset_sec : gyro sample at (camera_stamp + time_offset_sec) matches the
                    camera frame stamped camera_stamp -> set camera_node
                    sync_time_offset_sec to this value.
  axis_rotation   : row-major rotation mapping the CURRENT /imu vectors to the
                    mpu6050_node output frame camera_imu_link (the URDF
                    mix415_optical_joint rpy is applied automatically, default
                    -pi/2 0 -pi/2) -> set mpu6050_node axis_rotation to it.
  R_optical_imu   : diagnostic, maps current /imu vectors to the camera optical
                    frame (x right, y down, z forward).
  residual_rms_rad_s / pairs / mean_angular_speed_rad_s : diagnostics.

Run the recording with /imu in its raw chip frame (axis_rotation identity,
calibrate_on_start false with calibration_file loaded) for a first calibration;
if you re-run after applying axis_rotation the tool reports the residual
rotation (identity when the applied mapping is correct).

Self-test with synthetic motion: --self-test
"""
import argparse
import math
import os
import sys

import cv2
import numpy as np
import yaml


def rot_from_vec(v):
    return cv2.Rodrigues(np.asarray(v, dtype=np.float64).reshape(3, 1))[0]


def vec_from_rot(R):
    return cv2.Rodrigues(np.asarray(R, dtype=np.float64))[0].ravel()


def kabsch(a, b):
    """Return R minimizing sum ||b_i - R a_i||^2 (a,b: N x 3)."""
    H = a.T @ b
    U, S, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    D = np.diag([1.0, 1.0, d])
    return Vt.T @ D @ U.T


def interp_vec(times, values, t):
    """Linear interpolation of N x 3 values at time t; None if out of range."""
    if t < times[0] or t > times[-1]:
        return None
    i = int(np.searchsorted(times, t))
    if i <= 0:
        return values[0]
    if i >= len(times):
        return values[-1]
    t0, t1 = times[i - 1], times[i]
    a = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
    return values[i - 1] + a * (values[i] - values[i - 1])


def solve(cam_times, cam_omega, imu_times, imu_omega, search, step):
    """Find time offset and R minimizing ||cam_omega - R imu_omega(t+offset)||."""
    best = None
    for off in np.arange(-search, search + 1e-9, step):
        pairs_c, pairs_i = [], []
        for t, wc in zip(cam_times, cam_omega):
            wi = interp_vec(imu_times, imu_omega, t + off)
            if wi is None:
                continue
            pairs_c.append(wc)
            pairs_i.append(wi)
        if len(pairs_c) < 10:
            continue
        C = np.array(pairs_c)
        I = np.array(pairs_i)
        R = kabsch(I, C)
        resid = C - (R @ I.T).T
        rms = float(np.sqrt(np.mean(np.sum(resid ** 2, axis=1))))
        if best is None or rms < best[0]:
            best = (rms, float(off), R, len(pairs_c))
    return best


def self_test():
    rng = np.random.default_rng(7)
    R_true = rot_from_vec([0.4, -0.9, 0.7])
    off_true = 0.0123
    imu_t = np.arange(0.0, 6.0, 0.01)
    w = np.stack([
        1.2 * np.sin(2.0 * imu_t + 0.3) + 0.6 * np.sin(5.0 * imu_t),
        0.9 * np.cos(1.7 * imu_t) + 0.5 * np.sin(4.0 * imu_t + 0.8),
        1.1 * np.sin(2.6 * imu_t + 1.1) + 0.4 * np.cos(6.0 * imu_t)],
        axis=1)
    cam_t = np.arange(0.2, 5.8, 0.02)
    cam_w = np.array([R_true @ interp_vec(imu_t, w, t + off_true) for t in cam_t])
    rms, off, R, n = solve(cam_t, cam_w, imu_t, w, 0.05, 0.0005)
    R_err = np.degrees(np.arccos(np.clip((np.trace(R.T @ R_true) - 1) / 2, -1, 1)))
    print(f'self-test: offset_true={off_true:.4f} recovered={off:.4f} '
          f'rotation_error={R_err:.4f} deg rms={rms:.5f} pairs={n}')
    return abs(off - off_true) < 0.002 and R_err < 0.5


def rpy_to_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def load_camera_info(path):
    data = yaml.safe_load(open(path))
    K = np.array(data['camera_matrix']['data'], dtype=np.float64).reshape(3, 3)
    d = np.array(data.get('distortion_coefficients', {}).get('data', [0, 0, 0, 0, 0]),
                 dtype=np.float64).ravel()
    return K, d


def read_bag(path, K, dist, pattern):
    from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image, Imu, CameraInfo

    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id='mcap'),
                ConverterOptions(input_serialization_format='cdr',
                                 output_serialization_format='cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    img_topic = imu_topic = None
    for name, typ in types.items():
        if typ == 'sensor_msgs/msg/Image':
            img_topic = name
        elif typ == 'sensor_msgs/msg/Imu':
            imu_topic = name
    if img_topic is None or imu_topic is None:
        raise RuntimeError(f'bag needs Image and Imu topics, found {types}')
    objp = np.zeros((pattern[0] * pattern[1], 3), np.float64)
    objp[:, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2)
    pose_t, pose_R = [], []
    imu_t, imu_w = [], []
    flags = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_ADAPTIVE_THRESH
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == imu_topic:
            msg = deserialize_message(data, Imu)
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            imu_t.append(t)
            imu_w.append([msg.angular_velocity.x, msg.angular_velocity.y,
                          msg.angular_velocity.z])
        elif topic == img_topic:
            msg = deserialize_message(data, Image)
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if msg.encoding == 'rgb8':
                img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)[:, :, ::-1]
            elif msg.encoding == 'bgr8':
                img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
            else:
                continue
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            ok, corners = cv2.findChessboardCornersSB(gray, pattern, flags)
            if not ok:
                ok, corners = cv2.findChessboardCorners(gray, pattern, flags)
                if ok:
                    corners = cv2.cornerSubPix(
                        gray, corners, (5, 5), (-1, -1),
                        (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3))
            if not ok:
                continue
            ok, rvec, tvec = cv2.solvePnP(objp.astype(np.float32), corners, K, dist)
            if ok:
                pose_t.append(t)
                pose_R.append(rot_from_vec(rvec))
    order = np.argsort(imu_t)
    imu_t = np.array(imu_t)[order]
    imu_w = np.array(imu_w)[order]
    return (np.array(pose_t), pose_R), (imu_t, imu_w)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', default='')
    ap.add_argument('--camera-info', default='')
    ap.add_argument('--pattern', default='9x6')
    ap.add_argument('--output', default=os.path.expanduser('~/robot-calibration/camera_imu.yaml'))
    ap.add_argument('--search-ms', type=float, default=80.0)
    ap.add_argument('--step-ms', type=float, default=0.5)
    ap.add_argument('--self-test', action='store_true')
    ap.add_argument('--optical-rpy', default='-1.5707963267948966,0,-1.5707963267948966',
                    help='URDF rpy of mix415_optical_joint (camera_link -> optical frame)')
    args = ap.parse_args()
    if args.self_test:
        sys.exit(0 if self_test() else 1)
    pattern = tuple(int(v) for v in args.pattern.lower().split('x'))
    K, dist = load_camera_info(args.camera_info)
    (pose_t, pose_R), (imu_t, imu_w) = read_bag(args.bag, K, dist, pattern)
    if len(pose_t) < 8:
        print(f'ERROR: only {len(pose_t)} checkerboard poses detected; need >= 8. '
              'Record longer and keep the board fully visible while rotating.')
        sys.exit(1)
    cam_t, cam_w = [], []
    for i in range(len(pose_t) - 1):
        dt = pose_t[i + 1] - pose_t[i]
        if not (0.002 < dt < 0.2):
            continue
        dR = pose_R[i] @ pose_R[i + 1].T  # camera rotation in camera frame
        w = vec_from_rot(dR) / dt
        cam_t.append((pose_t[i] + pose_t[i + 1]) / 2)
        cam_w.append(w)
    cam_w = np.array(cam_w)
    mean_speed = float(np.mean(np.linalg.norm(cam_w, axis=1)))
    print(f'camera motion samples: {len(cam_w)} (mean |omega|={mean_speed:.2f} rad/s), '
          f'imu samples: {len(imu_t)}')
    if mean_speed < 0.15:
        print('WARNING: camera motion is too slow; rotate faster for a reliable time offset.')
    best = solve(cam_t, cam_w, imu_t, imu_w, args.search_ms / 1000.0, args.step_ms / 1000.0)
    if best is None:
        print('ERROR: no overlapping samples; check timestamps/clocks')
        sys.exit(1)
    rms, off, R, n = best
    # R maps the currently published /imu vectors to the camera optical frame.
    # axis_rotation maps them to camera_imu_link = camera_link orientation.
    rpy = [float(v) for v in args.optical_rpy.split(',')]
    R_link_optical = rpy_to_matrix(*rpy)  # URDF: parent=camera_link, child=optical
    R_link_imu = R_link_optical @ R
    euler = cv2.RQDecomp3x3(R)[0] if hasattr(cv2, 'RQDecomp3x3') else None
    data = {
        'time_offset_sec': off,
        'axis_rotation': [float(v) for v in R_link_imu.ravel()],
        'R_optical_imu': [float(v) for v in R.ravel()],
        'optical_rpy_rad': rpy,
        'residual_rms_rad_s': rms,
        'pairs': n,
        'mean_angular_speed_rad_s': mean_speed,
        'notes': ('time_offset_sec: gyro(t_cam + offset) matches camera frame t_cam; '
                  'set camera_node sync_time_offset_sec to this value. '
                  'axis_rotation: row-major rotation mapping the current /imu vectors '
                  'to camera_imu_link; set mpu6050_node axis_rotation to it.'),
    }
    if euler is not None:
        data['euler_xyz_deg'] = [float(v) for v in euler]
    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    print(f'time offset = {off * 1000:.2f} ms (residual {rms:.4f} rad/s, {n} pairs)')
    print(f'axis_rotation (row-major): {data["axis_rotation"]}')
    print(f'wrote {args.output}')


if __name__ == '__main__':
    main()
