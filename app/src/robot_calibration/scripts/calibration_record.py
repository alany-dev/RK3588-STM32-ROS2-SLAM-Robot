#!/usr/bin/env python3
"""Shared schema/helpers for the versioned robot calibration record.

Schema `robot-calibration-v1` is a human-readable YAML document loaded by
robot_webrtc_av (calibration_file / eis_calibration_file).  The legacy
ticket-02 JSON record (measured.calibration.*) is still accepted when used as
a base/input for migration.
"""
import datetime
import hashlib
import json
import math
import os

import yaml

SCHEMA_VERSION = "robot-calibration-v1"
DEFAULT_WIDTH = 1920
DEFAULT_HEIGHT = 1080
DEFAULT_STABILIZED_WIDTH = 1536
DEFAULT_STABILIZED_HEIGHT = 864


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


def _numbers(value):
    if not isinstance(value, (list, tuple)):
        return None
    out = []
    for item in value:
        if not _finite(item):
            return None
        out.append(float(item))
    return out


def parse_matrix(value):
    """Return a flat list of 9 finite floats from a 9-list or 3x3 nested list."""
    if isinstance(value, dict) and "data" in value:
        value = value["data"]
    if not isinstance(value, (list, tuple)):
        return None
    if len(value) == 9 and all(_finite(v) for v in value):
        return [float(v) for v in value]
    if len(value) == 3 and all(isinstance(row, (list, tuple)) and len(row) == 3 for row in value):
        flat = [v for row in value for v in row]
        if all(_finite(v) for v in flat):
            return [float(v) for v in flat]
    return None


def mat3_multiply(a, b):
    return [
        sum(a[row * 3 + k] * b[k * 3 + col] for k in range(3))
        for row in range(3) for col in range(3)
    ]


def mat3_transpose(a):
    return [a[col * 3 + row] for row in range(3) for col in range(3)]


def rpy_to_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = [1.0, 0.0, 0.0, 0.0, cr, -sr, 0.0, sr, cr]
    ry = [cp, 0.0, sp, 0.0, 1.0, 0.0, -sp, 0.0, cp]
    rz = [cy, -sy, 0.0, sy, cy, 0.0, 0.0, 0.0, 1.0]
    return mat3_multiply(rz, mat3_multiply(ry, rx))


def derive_r_optical_imu(axis_rotation, optical_rpy_rad):
    if not is_rotation(axis_rotation):
        return None
    rpy = _numbers(optical_rpy_rad)
    if rpy is None or len(rpy) != 3:
        return None
    r_link_optical = rpy_to_matrix(rpy[0], rpy[1], rpy[2])
    result = mat3_multiply(mat3_transpose(r_link_optical), axis_rotation)
    return result if is_rotation(result) else None


def is_rotation(matrix):
    if matrix is None or len(matrix) != 9:
        return False
    r = matrix
    # R^T R ~= I and det(R) ~= +1
    def dot(i, j):
        return sum(r[k * 3 + i] * r[k * 3 + j] for k in range(3))
    for i in range(3):
        for j in range(3):
            expected = 1.0 if i == j else 0.0
            if abs(dot(i, j) - expected) > 1e-2:
                return False
    det = (
        r[0] * (r[4] * r[8] - r[5] * r[7])
        - r[1] * (r[3] * r[8] - r[5] * r[6])
        + r[2] * (r[3] * r[7] - r[4] * r[6])
    )
    return abs(det - 1.0) <= 1e-2


def valid_intrinsics(matrix):
    if matrix is None or len(matrix) != 9:
        return False
    return (
        matrix[0] > 0.0
        and matrix[4] > 0.0
        and abs(matrix[1]) <= 1e-6
        and abs(matrix[3]) <= 1e-6
        and abs(matrix[6]) <= 1e-9
        and abs(matrix[7]) <= 1e-9
        and abs(matrix[8] - 1.0) <= 1e-6
    )


def compute_k_stab(k_matrix, width, height, stabilized_width, stabilized_height):
    if not valid_intrinsics(k_matrix):
        return None
    if not (width > 0 and height > 0 and stabilized_width > 0 and stabilized_height > 0):
        return None
    if stabilized_width > width or stabilized_height > height:
        return None
    dx = (float(width) - float(stabilized_width)) / 2.0
    dy = (float(height) - float(stabilized_height)) / 2.0
    return [
        k_matrix[0], 0.0, k_matrix[2] - dx,
        0.0, k_matrix[4], k_matrix[5] - dy,
        0.0, 0.0, 1.0,
    ]


def normalize_direction(raw):
    if not isinstance(raw, str):
        return None
    value = raw.strip().lower()
    if value in ("top_to_bottom", "top-to-bottom", "top_down", "top-to-bottom-readout"):
        return "top_to_bottom"
    if value in ("bottom_to_top", "bottom-to-top", "bottom_up"):
        return "bottom_to_top"
    return None


def distortion_five(value):
    if isinstance(value, dict) and "data" in value:
        value = value["data"]
    items = _numbers(value) if isinstance(value, (list, tuple)) else None
    if items is None or len(items) < 4:
        return None
    return items[:5] + [0.0] * max(0, 5 - len(items))


def exposure_available_from_path(path):
    return isinstance(path, str) and bool(path) and "unavailable" not in path.lower()


def load_yaml_file(path):
    with open(path, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a YAML mapping")
    return data


def extract_fields(data):
    """Extract normalized calibration fields from robot-calibration-v1 or legacy JSON."""
    fields = {}
    if not isinstance(data, dict):
        return fields
    version = data.get("calibration_version")
    if isinstance(version, str) and version.strip():
        fields["calibration_version"] = version.strip()

    camera = data.get("camera") if isinstance(data.get("camera"), dict) else {}
    measured = data.get("measured") if isinstance(data.get("measured"), dict) else {}
    legacy_cal = measured.get("calibration") if isinstance(measured.get("calibration"), dict) else {}
    legacy_cam = legacy_cal.get("camera_intrinsics") if isinstance(legacy_cal.get("camera_intrinsics"), dict) else {}

    k_matrix = parse_matrix(camera.get("K")) if camera else None
    if k_matrix is None:
        k_matrix = parse_matrix(legacy_cam.get("K"))
    if k_matrix is not None:
        fields["K"] = k_matrix
    d_value = camera.get("D") if camera else None
    if d_value is None:
        d_value = legacy_cam.get("D")
    d_list = distortion_five(d_value)
    if d_list is not None:
        fields["D"] = d_list

    def pick(*values):
        for value in values:
            if value is not None:
                return value
        return None

    width = pick(camera.get("width"), legacy_cam.get("width"))
    height = pick(camera.get("height"), legacy_cam.get("height"))
    if _finite(width) and width > 0:
        fields["width"] = int(width)
    if _finite(height) and height > 0:
        fields["height"] = int(height)
    sw = pick(camera.get("stabilized_width"), legacy_cam.get("stabilized_width"))
    sh = pick(camera.get("stabilized_height"), legacy_cam.get("stabilized_height"))
    if _finite(sw) and sw > 0:
        fields["stabilized_width"] = int(sw)
    if _finite(sh) and sh > 0:
        fields["stabilized_height"] = int(sh)
    name = pick(camera.get("name"), camera.get("camera_name"))
    if isinstance(name, str) and name:
        fields["camera_name"] = name
    rms = camera.get("rms_reprojection_px")
    if _finite(rms):
        fields["rms_reprojection_px"] = float(rms)

    k_stab = parse_matrix(camera.get("K_stab")) if camera else None
    if k_stab is None:
        k_stab = parse_matrix(legacy_cal.get("K_stab"))
    if k_stab is not None:
        fields["K_stab"] = k_stab

    camera_imu = data.get("camera_imu") if isinstance(data.get("camera_imu"), dict) else {}
    legacy_ext = legacy_cal.get("camera_imu_extrinsics") if isinstance(legacy_cal.get("camera_imu_extrinsics"), dict) else {}
    r_opt = parse_matrix(camera_imu.get("R_optical_imu")) if camera_imu else None
    if r_opt is None:
        r_opt = parse_matrix(legacy_ext.get("R_optical_imu"))
    imu = data.get("imu") if isinstance(data.get("imu"), dict) else {}
    axis_rotation = parse_matrix(
        pick(camera_imu.get("axis_rotation"), imu.get("axis_rotation"))
    ) if camera_imu else parse_matrix(imu.get("axis_rotation"))
    optical_rpy_rad = _numbers(camera_imu.get("optical_rpy_rad")) if camera_imu else None
    if optical_rpy_rad is not None and len(optical_rpy_rad) != 3:
        optical_rpy_rad = None
    if r_opt is None:
        r_opt = derive_r_optical_imu(axis_rotation, optical_rpy_rad)
    if r_opt is not None:
        fields["R_optical_imu"] = r_opt
    if optical_rpy_rad is not None:
        fields["optical_rpy_rad"] = optical_rpy_rad
    time_offset = pick(
        camera_imu.get("time_offset_sec"),
        camera_imu.get("sync_time_offset_sec"),
        legacy_cal.get("time_offset_sec"))
    if _finite(time_offset):
        fields["time_offset_sec"] = float(time_offset)
    residual = camera_imu.get("residual_rms_rad_s")
    if _finite(residual):
        fields["residual_rms_rad_s"] = float(residual)
    pairs = camera_imu.get("pairs")
    if _finite(pairs):
        fields["pairs"] = int(pairs)

    gyro_bias = imu.get("gyro_bias_dps")
    if gyro_bias is None:
        legacy_bias = legacy_cal.get("imu_bias") if isinstance(legacy_cal.get("imu_bias"), dict) else {}
        legacy_gyro = legacy_bias.get("gyro_dps") if isinstance(legacy_bias.get("gyro_dps"), dict) else {}
        if legacy_gyro:
            gyro_bias = [legacy_gyro.get("x"), legacy_gyro.get("y"), legacy_gyro.get("z")]
    if isinstance(gyro_bias, dict):
        gyro_bias = [gyro_bias.get("x"), gyro_bias.get("y"), gyro_bias.get("z")]
    gyro_list = _numbers(gyro_bias) if isinstance(gyro_bias, (list, tuple)) else None
    if gyro_list is not None and len(gyro_list) == 3:
        fields["gyro_bias_dps"] = gyro_list
    for key in ("gyro_noise_dps", "accel_bias_mps2", "accel_scale"):
        value = _numbers(imu.get(key)) if imu else None
        if value is not None and len(value) == 3:
            fields[key] = value
    if axis_rotation is not None:
        fields["axis_rotation"] = axis_rotation
    rate = imu.get("rate_hz")
    if _finite(rate):
        fields["rate_hz"] = float(rate)

    timing = data.get("timing") if isinstance(data.get("timing"), dict) else {}
    readout = pick(timing.get("readout_time_ms"), legacy_cal.get("readout_time_ms"))
    if _finite(readout):
        fields["readout_time_ms"] = float(readout)
    direction = pick(timing.get("readout_direction"), legacy_cal.get("readout_direction"))
    normalized_direction = normalize_direction(direction)
    if normalized_direction:
        fields["readout_direction"] = normalized_direction
    exposure_path = pick(timing.get("exposure_time_path"), legacy_cal.get("exposure_time_path"))
    if isinstance(exposure_path, str) and exposure_path:
        fields["exposure_time_path"] = exposure_path
    exposure_available = pick(timing.get("exposure_time_available"), legacy_cal.get("exposure_time_available"))
    if isinstance(exposure_available, bool):
        fields["exposure_time_available"] = exposure_available
    elif exposure_available_from_path(exposure_path):
        fields["exposure_time_available"] = True

    eis = data.get("eis") if isinstance(data.get("eis"), dict) else {}
    lookahead = pick(eis.get("lookahead_frames"), legacy_cal.get("lookahead_frames"))
    if _finite(lookahead) and lookahead >= 0:
        fields["lookahead_frames"] = int(lookahead)
    return fields


def validate_fields(fields):
    missing = []

    def add(name):
        if name not in missing:
            missing.append(name)

    if not fields.get("calibration_version"):
        add("calibration_version")
    if not valid_intrinsics(fields.get("K")):
        add("camera_intrinsics.K")
    d_value = fields.get("D")
    if not (isinstance(d_value, list) and len(d_value) >= 4 and all(_finite(v) for v in d_value)):
        add("camera_intrinsics.D")
    width = fields.get("width", DEFAULT_WIDTH)
    height = fields.get("height", DEFAULT_HEIGHT)
    sw = fields.get("stabilized_width", DEFAULT_STABILIZED_WIDTH)
    sh = fields.get("stabilized_height", DEFAULT_STABILIZED_HEIGHT)
    if not (
        _finite(width) and _finite(height) and _finite(sw) and _finite(sh)
        and width > 0 and height > 0 and sw > 0 and sh > 0
        and sw <= width and sh <= height and int(sw) % 2 == 0 and int(sh) % 2 == 0
    ):
        add("camera_intrinsics.stabilized_size")
    k_stab = fields.get("K_stab")
    if not (valid_intrinsics(k_stab)):
        add("K_stab")
    if not is_rotation(fields.get("R_optical_imu")):
        add("R_optical_imu")
    if not _finite(fields.get("time_offset_sec")):
        add("time_offset_sec")
    readout = fields.get("readout_time_ms")
    if not (_finite(readout) and 0.0 < float(readout) < 1000.0):
        add("readout_time_ms")
    if normalize_direction(fields.get("readout_direction")) is None:
        add("readout_direction")
    if not fields.get("exposure_time_available"):
        add("per_frame_exposure_time")
    gyro_bias = fields.get("gyro_bias_dps")
    if not (isinstance(gyro_bias, list) and len(gyro_bias) == 3 and all(_finite(v) for v in gyro_bias)):
        add("imu_bias.gyro_dps")
    return missing


def validate_record(record):
    fields = extract_fields(record)
    missing = validate_fields(fields)
    return len(missing) == 0, missing


def _camera_info_fields(path):
    data = load_yaml_file(path)
    fields = {}
    k_matrix = parse_matrix(data.get("camera_matrix"))
    if k_matrix is not None:
        fields["K"] = k_matrix
    d_list = distortion_five(data.get("distortion_coefficients"))
    if d_list is not None:
        fields["D"] = d_list
    width = data.get("image_width")
    height = data.get("image_height")
    if _finite(width) and width > 0:
        fields["width"] = int(width)
    if _finite(height) and height > 0:
        fields["height"] = int(height)
    name = data.get("camera_name")
    if isinstance(name, str) and name:
        fields["camera_name"] = name
    return fields


def _camera_calibration_fields(path):
    data = load_yaml_file(path)
    fields = {}
    k_matrix = parse_matrix(data.get("K"))
    if k_matrix is not None:
        fields["K"] = k_matrix
    d_list = distortion_five(data.get("D"))
    if d_list is not None:
        fields["D"] = d_list
    for key in ("width", "height", "stabilized_width", "stabilized_height"):
        value = data.get(key)
        if _finite(value) and value > 0:
            fields[key] = int(value)
    name = data.get("camera_name") or data.get("name")
    if isinstance(name, str) and name:
        fields["camera_name"] = name
    rms = data.get("rms_reprojection_px")
    if _finite(rms):
        fields["rms_reprojection_px"] = float(rms)
    return fields


def _imu_fields(path):
    data = load_yaml_file(path)
    fields = {}
    for key in ("gyro_bias_dps", "gyro_noise_dps", "accel_bias_mps2", "accel_scale"):
        value = _numbers(data.get(key))
        if value is not None and len(value) == 3:
            fields[key] = value
    axis_rotation = parse_matrix(data.get("axis_rotation"))
    if axis_rotation is not None:
        fields["axis_rotation"] = axis_rotation
    rate = data.get("rate_hz")
    if _finite(rate):
        fields["rate_hz"] = float(rate)
    return fields


def _camera_imu_fields(path):
    data = load_yaml_file(path)
    fields = {}
    r_opt = parse_matrix(data.get("R_optical_imu"))
    if r_opt is not None:
        fields["R_optical_imu"] = r_opt
    time_offset = data.get("time_offset_sec")
    if _finite(time_offset):
        fields["time_offset_sec"] = float(time_offset)
    residual = data.get("residual_rms_rad_s")
    if _finite(residual):
        fields["residual_rms_rad_s"] = float(residual)
    pairs = data.get("pairs")
    if _finite(pairs):
        fields["pairs"] = int(pairs)
    axis_rotation = parse_matrix(data.get("axis_rotation"))
    if axis_rotation is not None:
        fields["axis_rotation"] = axis_rotation
    optical_rpy_rad = _numbers(data.get("optical_rpy_rad"))
    if optical_rpy_rad is not None and len(optical_rpy_rad) == 3:
        fields["optical_rpy_rad"] = optical_rpy_rad
    return fields


def _timing_fields(path):
    data = load_yaml_file(path)
    fields = {}
    if _finite(data.get("readout_time_ms")):
        fields["readout_time_ms"] = float(data["readout_time_ms"])
    direction = normalize_direction(data.get("readout_direction"))
    if direction:
        fields["readout_direction"] = direction
    if isinstance(data.get("exposure_time_path"), str):
        fields["exposure_time_path"] = data["exposure_time_path"]
    if isinstance(data.get("exposure_time_available"), bool):
        fields["exposure_time_available"] = data["exposure_time_available"]
    elif exposure_available_from_path(data.get("exposure_time_path")):
        fields["exposure_time_available"] = True
    return fields


def build_record(
    base=None,
    camera_info=None,
    camera_calibration=None,
    imu=None,
    camera_imu=None,
    timing=None,
    version=None,
    now=None,
):
    fields = extract_fields(base) if isinstance(base, dict) else {}
    if camera_info:
        fields.update(_camera_info_fields(camera_info))
    if camera_calibration:
        fields.update(_camera_calibration_fields(camera_calibration))
    if imu:
        fields.update(_imu_fields(imu))
    if camera_imu:
        imu_cal = _camera_imu_fields(camera_imu)
        axis_rotation = imu_cal.pop("axis_rotation", None)
        fields.update(imu_cal)
        if axis_rotation is not None and "axis_rotation" not in fields:
            fields["axis_rotation"] = axis_rotation
    if timing:
        fields.update(_timing_fields(timing))

    fields.setdefault("width", DEFAULT_WIDTH)
    fields.setdefault("height", DEFAULT_HEIGHT)
    fields.setdefault("stabilized_width", DEFAULT_STABILIZED_WIDTH)
    fields.setdefault("stabilized_height", DEFAULT_STABILIZED_HEIGHT)
    if fields.get("K") is not None and (
        camera_info or camera_calibration or "K_stab" not in fields
    ):
        computed = compute_k_stab(
            fields["K"], fields["width"], fields["height"],
            fields["stabilized_width"], fields["stabilized_height"])
        if computed is not None:
            fields["K_stab"] = computed
    fields.setdefault("lookahead_frames", 0)

    content_for_hash = {k: v for k, v in sorted(fields.items()) if k != "calibration_version"}
    digest = hashlib.sha256(
        json.dumps(content_for_hash, sort_keys=True, separators=(",", ":")).encode("utf-8")
    ).hexdigest()[:8]
    timestamp = now or datetime.datetime.now(datetime.timezone.utc)
    generated_at = timestamp.strftime("%Y-%m-%dT%H:%M:%SZ")
    if version is None or not str(version).strip():
        version = timestamp.strftime("%Y%m%dT%H%M%SZ") + "-" + digest
    fields["calibration_version"] = str(version).strip()

    record = {
        "schema_version": SCHEMA_VERSION,
        "calibration_version": fields["calibration_version"],
        "generated_at": generated_at,
    }
    camera = {}
    if fields.get("camera_name"):
        camera["name"] = fields["camera_name"]
    for key in ("width", "height", "stabilized_width", "stabilized_height"):
        if key in fields:
            camera[key] = int(fields[key])
    for key in ("K", "D", "K_stab"):
        if key in fields and fields[key] is not None:
            camera[key] = [float(v) for v in fields[key]]
    if "rms_reprojection_px" in fields:
        camera["rms_reprojection_px"] = float(fields["rms_reprojection_px"])
    if camera:
        record["camera"] = camera

    camera_imu_section = {}
    if fields.get("R_optical_imu") is not None:
        camera_imu_section["R_optical_imu"] = [float(v) for v in fields["R_optical_imu"]]
    for key in ("time_offset_sec", "residual_rms_rad_s"):
        if key in fields and fields[key] is not None:
            camera_imu_section[key] = float(fields[key])
    if "optical_rpy_rad" in fields and fields["optical_rpy_rad"] is not None:
        camera_imu_section["optical_rpy_rad"] = [
            float(v) for v in fields["optical_rpy_rad"]]
    if "pairs" in fields:
        camera_imu_section["pairs"] = int(fields["pairs"])
    if camera_imu_section:
        record["camera_imu"] = camera_imu_section

    imu_section = {}
    for key in ("gyro_bias_dps", "gyro_noise_dps", "accel_bias_mps2", "accel_scale"):
        if key in fields and fields[key] is not None:
            imu_section[key] = [float(v) for v in fields[key]]
    if "axis_rotation" in fields and fields["axis_rotation"] is not None:
        imu_section["axis_rotation"] = [float(v) for v in fields["axis_rotation"]]
    if "rate_hz" in fields and fields["rate_hz"] is not None:
        imu_section["rate_hz"] = float(fields["rate_hz"])
    if imu_section:
        record["imu"] = imu_section

    timing_section = {}
    if "readout_time_ms" in fields and fields["readout_time_ms"] is not None:
        timing_section["readout_time_ms"] = float(fields["readout_time_ms"])
    if "readout_direction" in fields and fields["readout_direction"]:
        timing_section["readout_direction"] = fields["readout_direction"]
    if "exposure_time_available" in fields:
        timing_section["exposure_time_available"] = bool(fields["exposure_time_available"])
    if "exposure_time_path" in fields and fields["exposure_time_path"]:
        timing_section["exposure_time_path"] = fields["exposure_time_path"]
    if timing_section:
        record["timing"] = timing_section

    record["eis"] = {"lookahead_frames": int(fields.get("lookahead_frames", 0))}
    return record


def write_record(path, record):
    directory = os.path.dirname(os.path.abspath(path))
    if directory:
        os.makedirs(directory, exist_ok=True)
    with open(path, "w", encoding="utf-8") as handle:
        yaml.safe_dump(record, handle, sort_keys=False, allow_unicode=True)


def summary(record):
    complete, missing = validate_record(record)
    fields = extract_fields(record)
    return {
        "schema_version": record.get("schema_version", SCHEMA_VERSION),
        "calibration_version": fields.get("calibration_version", ""),
        "complete": complete,
        "missing_fields": missing,
    }
