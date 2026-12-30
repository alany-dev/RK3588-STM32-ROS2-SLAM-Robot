#!/usr/bin/env python3
"""Camera intrinsic calibration for the AV calibration/debug mode.

Live mode: subscribe to /robot_webrtc/av/image_raw (published by
robot_webrtc_av with calibration_mode:=true), auto-collect checkerboard views,
calibrate with OpenCV and write a ROS camera_info YAML loadable by the AV node
(camera_info_url: file:///path/camera_info.yaml) plus a camera_calibration.yaml
sidecar consumed by build_calibration_record.py.

  ros2 run robot_calibration calibrate_camera.py --pattern 9x6 --square 0.025 \
      --views 25 --output ~/robot-calibration/camera_info.yaml

Offline mode (recalibrate from saved views):

  ros2 run robot_calibration calibrate_camera.py --from-images ~/robot-calibration/camera_views

Self-test (synthetic views, no camera needed):

  ros2 run robot_calibration calibrate_camera.py --self-test
"""
import argparse
import glob
import os
import sys
import time

import cv2
import numpy as np
import yaml


def image_to_numpy(msg):
    if msg.encoding == 'rgb8':
        return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)[:, :, ::-1].copy()
    if msg.encoding == 'bgr8':
        return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3).copy()
    if msg.encoding in ('mono8', '8UC1'):
        return cv2.cvtColor(np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width),
                            cv2.COLOR_GRAY2BGR)
    raise RuntimeError(f'unsupported encoding {msg.encoding}')


def find_corners(gray, pattern):
    flags = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_ADAPTIVE_THRESH
    if hasattr(cv2, 'findChessboardCornersSB'):
        ok, corners = cv2.findChessboardCornersSB(gray, pattern, flags)
        if ok:
            return ok, corners
    ok, corners = cv2.findChessboardCorners(gray, pattern, flags)
    if ok:
        corners = cv2.cornerSubPix(
            gray, corners, (5, 5), (-1, -1),
            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3))
    return ok, corners


def calibrate(images, pattern, square, output, camera_name, calibration_output=''):
    objp = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2) * square
    objpoints, imgpoints, used, size = [], [], [], None
    for path, img in images:
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        ok, corners = find_corners(gray, pattern)
        if not ok:
            print(f'  skip {path}: no checkerboard')
            continue
        objpoints.append(objp)
        imgpoints.append(corners.astype(np.float32))
        used.append(path)
        size = gray.shape[::-1]
    if len(used) < 5:
        print(f'ERROR: only {len(used)} valid views; need at least 5 (use 15-25).')
        return False
    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(
        objpoints, imgpoints, size, None, None, flags=0)
    per_view = []
    for i in range(len(used)):
        proj, _ = cv2.projectPoints(objpoints[i], rvecs[i], tvecs[i], K, dist)
        err = cv2.norm(imgpoints[i], proj, cv2.NORM_L2) / np.sqrt(len(proj))
        per_view.append(float(err))
    print(f'calibrated with {len(used)} views, image size {size[0]}x{size[1]}')
    print(f'RMS reprojection error: {rms:.4f} px (mean per-view {np.mean(per_view):.4f}, '
          f'max {np.max(per_view):.4f})')
    print(f'fx={K[0,0]:.3f} fy={K[1,1]:.3f} cx={K[0,2]:.3f} cy={K[1,2]:.3f}')
    print('distortion k1,k2,p1,p2,k3 = ' + ' '.join(f'{v:.6f}' for v in dist.ravel()[:5]))
    if rms > 1.0:
        print('WARNING: RMS > 1.0 px; redo with more varied, sharp, well-lit views.')
    data = {
        'image_width': int(size[0]),
        'image_height': int(size[1]),
        'camera_name': camera_name,
        'camera_matrix': {'rows': 3, 'cols': 3, 'data': [float(v) for v in K.ravel()]},
        'distortion_model': 'plumb_bob',
        'distortion_coefficients': {
            'rows': 1, 'cols': 5, 'data': [float(v) for v in dist.ravel()[:5]]},
        'rectification_matrix': {'rows': 3, 'cols': 3,
                                 'data': [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]},
        'projection_matrix': {
            'rows': 3, 'cols': 4,
            'data': [float(K[0, 0]), 0.0, float(K[0, 2]), 0.0,
                     0.0, float(K[1, 1]), float(K[1, 2]), 0.0,
                     0.0, 0.0, 1.0, 0.0]},
    }
    os.makedirs(os.path.dirname(os.path.abspath(output)), exist_ok=True)
    with open(output, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    print(f'wrote {output}')
    sidecar = calibration_output or os.path.join(
        os.path.dirname(os.path.abspath(output)), 'camera_calibration.yaml')
    calibration_data = {
        'camera_name': camera_name,
        'width': int(size[0]),
        'height': int(size[1]),
        'stabilized_width': int(size[0] * 0.8),
        'stabilized_height': int(size[1] * 0.8),
        'K': [float(v) for v in K.ravel()],
        'D': [float(v) for v in dist.ravel()[:5]],
        'rms_reprojection_px': float(rms),
        'views': len(used),
        'mean_view_error_px': float(np.mean(per_view)),
        'max_view_error_px': float(np.max(per_view)),
    }
    os.makedirs(os.path.dirname(os.path.abspath(sidecar)), exist_ok=True)
    with open(sidecar, 'w') as f:
        yaml.safe_dump(calibration_data, f, sort_keys=False)
    print(f'wrote {sidecar}')
    return True


def self_test(pattern, square, output):
    """Render synthetic checkerboard views with known intrinsics and verify recovery."""
    w, h = 1280, 720
    K_true = np.array([[900.0, 0, 640.0], [0, 900.0, 360.0], [0, 0, 1.0]])
    dist_true = np.array([-0.08, 0.02, 0.0005, -0.0003, 0.0])
    board = np.full(((pattern[1] + 2) * 80, (pattern[0] + 2) * 80), 255, np.uint8)
    for r in range(pattern[1] + 1):
        for c in range(pattern[0] + 1):
            if (r + c) % 2 == 0:
                board[(r + 1) * 80:(r + 2) * 80, (c + 1) * 80:(c + 2) * 80] = 0
    objp = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2) * square
    rng = np.random.default_rng(3)
    images = []
    for i in range(18):
        rvec = np.array([rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5), rng.uniform(-0.6, 0.6)])
        tvec = np.array([rng.uniform(-0.12, 0.12), rng.uniform(-0.08, 0.08), rng.uniform(0.45, 0.75)])
        corners, _ = cv2.projectPoints(objp, rvec, tvec, K_true, dist_true)
        corners = corners.reshape(-1, 2)
        src = np.array([[0, 0], [board.shape[1], 0], [board.shape[1], board.shape[0]],
                        [0, board.shape[0]]], np.float32)
        outer = np.zeros((4, 3), np.float32)
        outer[:, :2] = np.array([[-1, -1], [pattern[0] + 1, -1],
                                 [pattern[0] + 1, pattern[1] + 1], [-1, pattern[1] + 1]]) * square
        dst, _ = cv2.projectPoints(outer, rvec, tvec, K_true, dist_true)
        H = cv2.getPerspectiveTransform(src, dst.reshape(-1, 2).astype(np.float32))
        img = cv2.warpPerspective(board, H, (w, h), borderValue=128)
        images.append((f'synthetic_{i:02d}', cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)))
    ok = calibrate(images, pattern, square, output, 'imx415_cam0')
    if not ok:
        return False
    data = yaml.safe_load(open(output))
    K = np.array(data['camera_matrix']['data']).reshape(3, 3)
    err = abs(K[0, 0] - K_true[0, 0]) / K_true[0, 0]
    print(f'self-test focal error: {err * 100:.2f}%')
    return err < 0.05


def live(args):
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image

    class Cal(Node):
        def __init__(self):
            super().__init__('calibrate_camera')
            self.latest = None
            self.create_subscription(Image, args.topic, self.on_img, 5)

        def on_img(self, msg):
            self.latest = msg

    rclpy.init()
    node = Cal()
    views = []
    out_dir = args.views_dir
    os.makedirs(out_dir, exist_ok=True)
    print(f'collecting {args.views} views from {args.topic}; move the checkerboard slowly '
          'through different positions/angles (cover corners and tilt ~30-45 deg).')
    last_save = 0.0
    last_center = None
    t0 = time.time()
    while len(views) < args.views and time.time() - t0 < args.timeout:
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.latest is None:
            continue
        img = image_to_numpy(node.latest)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        ok, corners = find_corners(gray, args.pattern)
        if not ok or time.time() - last_save < args.min_interval:
            continue
        center = corners.reshape(-1, 2).mean(axis=0)
        if last_center is not None and np.linalg.norm(center - last_center) < 25:
            continue
        path = os.path.join(out_dir, f'view_{len(views):02d}.png')
        cv2.imwrite(path, img)
        views.append((path, img))
        last_center = center
        last_save = time.time()
        print(f'  captured view {len(views)}/{args.views} ({path})')
    rclpy.shutdown()
    if len(views) < args.views:
        print(f'only {len(views)} views captured before timeout; calibrating with what we have')
    return calibrate(views, args.pattern, args.square, args.output, args.camera_name,
                     args.calibration_output)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pattern', default='9x6', help='inner corners cols x rows')
    ap.add_argument('--square', type=float, default=0.025, help='square size in meters')
    ap.add_argument('--topic', default='/robot_webrtc/av/image_raw')
    ap.add_argument('--views', type=int, default=25)
    ap.add_argument('--min-interval', type=float, default=0.5)
    ap.add_argument('--timeout', type=float, default=180.0)
    ap.add_argument('--views-dir', default=os.path.expanduser('~/robot-calibration/camera_views'))
    ap.add_argument('--output', default=os.path.expanduser('~/robot-calibration/camera_info.yaml'))
    ap.add_argument('--calibration-output', default='',
                    help='sidecar YAML path (default: camera_calibration.yaml next to --output)')
    ap.add_argument('--camera-name', default='imx415_cam0')
    ap.add_argument('--from-images', default='')
    ap.add_argument('--self-test', action='store_true')
    args = ap.parse_args()
    args.pattern = tuple(int(v) for v in args.pattern.lower().split('x'))
    if args.self_test:
        ok = self_test(args.pattern, args.square, args.output)
        sys.exit(0 if ok else 1)
    if args.from_images:
        files = sorted(glob.glob(os.path.join(args.from_images, '*.png')) +
                       glob.glob(os.path.join(args.from_images, '*.jpg')))
        images = [(f, cv2.imread(f)) for f in files]
        sys.exit(0 if calibrate(images, args.pattern, args.square, args.output,
                                args.camera_name, args.calibration_output) else 1)
    sys.exit(0 if live(args) else 1)


if __name__ == '__main__':
    main()
