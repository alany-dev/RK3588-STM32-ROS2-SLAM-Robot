#!/usr/bin/env python3
"""Assemble a versioned calibration YAML from the robot_calibration outputs.

Inputs are optional; any missing input simply leaves those fields absent so
the record can be assembled incrementally and validated.  An existing legacy
record (tools/webrtc/media/eis_calibration_record.json) or robot-calibration-v1
YAML can be used as the base and overlaid with newly measured YAML files.

Examples:
  ros2 run robot_calibration build_calibration_record.py \
    --base-record tools/webrtc/media/eis_calibration_record.json \
    --camera-info ~/robot-calibration/camera_info.yaml \
    --camera-calibration ~/robot-calibration/camera_calibration.yaml \
    --imu ~/robot-calibration/imu_calibration.yaml \
    --camera-imu ~/robot-calibration/camera_imu.yaml \
    --output ~/robot-calibration/calibration.yaml
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calibration_record as record_lib


def main(argv=None):
    parser = argparse.ArgumentParser(description="Build a versioned robot calibration YAML")
    parser.add_argument("--base-record", default="", help="existing legacy JSON or v1 YAML record")
    parser.add_argument("--camera-info", default="", help="ROS CameraInfo YAML (camera_info.yaml)")
    parser.add_argument("--camera-calibration", default="",
                        help="calibrate_camera.py sidecar YAML (camera_calibration.yaml)")
    parser.add_argument("--imu", default="", help="calibrate_imu.py output (imu_calibration.yaml)")
    parser.add_argument("--camera-imu", default="", help="calibrate_camera_imu.py output (camera_imu.yaml)")
    parser.add_argument("--timing", default="", help="timing YAML (readout/exposure fields)")
    parser.add_argument("--readout-time-ms", type=float, default=None)
    parser.add_argument("--readout-direction", default="",
                        choices=["", "top_to_bottom", "bottom_to_top"])
    parser.add_argument("--exposure-time-path", default="")
    parser.add_argument("--exposure-time-available", action="store_true", default=None)
    parser.add_argument("--version", default="", help="explicit calibration_version (default auto)")
    parser.add_argument("--output", default=os.path.expanduser("~/robot-calibration/calibration.yaml"))
    parser.add_argument("--print-summary", action="store_true")
    args = parser.parse_args(argv)

    base = None
    if args.base_record:
        base = record_lib.load_yaml_file(args.base_record)
        if not base and args.base_record.lower().endswith(".json"):
            with open(args.base_record, "r", encoding="utf-8") as handle:
                base = json.load(handle)

    timing_overrides = {}
    if args.readout_time_ms is not None:
        timing_overrides["readout_time_ms"] = args.readout_time_ms
    if args.readout_direction:
        timing_overrides["readout_direction"] = args.readout_direction
    if args.exposure_time_path:
        timing_overrides["exposure_time_path"] = args.exposure_time_path
        if record_lib.exposure_available_from_path(args.exposure_time_path):
            timing_overrides["exposure_time_available"] = True
    if args.exposure_time_available is True:
        timing_overrides["exposure_time_available"] = True

    record = record_lib.build_record(
        base=base,
        camera_info=args.camera_info or None,
        camera_calibration=args.camera_calibration or None,
        imu=args.imu or None,
        camera_imu=args.camera_imu or None,
        timing=args.timing or None,
        version=args.version or None,
    )
    if timing_overrides:
        timing_section = record.setdefault("timing", {})
        timing_section.update(timing_overrides)
    record_lib.write_record(args.output, record)
    info = record_lib.summary(record)
    print("wrote %s" % args.output)
    print("calibration_version: %s" % info["calibration_version"])
    print("complete: %s" % ("true" if info["complete"] else "false"))
    if info["missing_fields"]:
        print("missing_fields: %s" % ", ".join(info["missing_fields"]))
    if args.print_summary:
        print(json.dumps(info, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
