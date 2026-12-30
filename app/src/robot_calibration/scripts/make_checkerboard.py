#!/usr/bin/env python3
"""Generate a printable checkerboard for camera / camera-IMU calibration.

Example (10x7 squares => 9x6 inner corners, 25 mm squares, 300 dpi):

  ros2 run robot_calibration make_checkerboard.py --output /tmp/checkerboard_9x6_25mm.png

Print at 100% (no "fit to page"), then measure one square with a ruler and pass
the measured size to calibrate_camera.py / calibrate_camera_imu.py --square.
"""
import argparse

import cv2
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cols', type=int, default=10, help='squares horizontally (inner corners = cols-1)')
    ap.add_argument('--rows', type=int, default=7, help='squares vertically (inner corners = rows-1)')
    ap.add_argument('--square-mm', type=float, default=25.0)
    ap.add_argument('--dpi', type=int, default=300)
    ap.add_argument('--output', default='checkerboard_9x6_25mm.png')
    args = ap.parse_args()

    px = int(round(args.square_mm / 25.4 * args.dpi))
    border = px  # one square white border on every side
    w = (args.cols + 2) * px
    h = (args.rows + 2) * px
    img = np.full((h, w), 255, np.uint8)
    for r in range(args.rows):
        for c in range(args.cols):
            if (r + c) % 2 == 0:
                y0 = border + r * px
                x0 = border + c * px
                img[y0:y0 + px, x0:x0 + px] = 0
    cv2.imwrite(args.output, img)
    print(f'wrote {args.output}: {w}x{h}px, {args.cols}x{args.rows} squares, '
          f'{px}px/square at {args.dpi}dpi')
    print(f'print at 100%: board pattern width = {args.cols * args.square_mm:.1f} mm, '
          f'height = {args.rows * args.square_mm:.1f} mm')
    print(f'inner corners: {args.cols - 1}x{args.rows - 1}')


if __name__ == '__main__':
    main()
