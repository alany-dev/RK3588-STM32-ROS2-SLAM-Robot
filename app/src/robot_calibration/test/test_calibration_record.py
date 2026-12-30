import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))

import yaml

import calibration_record as record_lib


def write_yaml(tmp_path, name, data):
    path = tmp_path / name
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    return str(path)


def test_build_complete_record_from_tool_outputs(tmp_path):
    camera_info = write_yaml(tmp_path, "camera_info.yaml", {
        "image_width": 1920,
        "image_height": 1080,
        "camera_name": "imx415_cam0",
        "camera_matrix": {"rows": 3, "cols": 3,
                          "data": [1000.0, 0.0, 960.0, 0.0, 1000.0, 540.0, 0.0, 0.0, 1.0]},
        "distortion_coefficients": {"rows": 1, "cols": 5,
                                    "data": [0.01, -0.02, 0.0, 0.0, 0.0]},
    })
    camera_sidecar = write_yaml(tmp_path, "camera_calibration.yaml", {
        "camera_name": "imx415_cam0", "width": 1920, "height": 1080,
        "stabilized_width": 1536, "stabilized_height": 864,
        "K": [1000.0, 0.0, 960.0, 0.0, 1000.0, 540.0, 0.0, 0.0, 1.0],
        "D": [0.01, -0.02, 0.0, 0.0, 0.0], "rms_reprojection_px": 0.42,
    })
    imu = write_yaml(tmp_path, "imu_calibration.yaml", {
        "gyro_bias_dps": [1.0, -2.0, 0.5],
        "gyro_noise_dps": [0.05, 0.05, 0.05],
        "accel_bias_mps2": [0.1, 0.2, 0.3],
        "accel_scale": [1.0, 1.0, 1.0],
        "axis_rotation": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
    })
    camera_imu = write_yaml(tmp_path, "camera_imu.yaml", {
        "time_offset_sec": 0.0123,
        "R_optical_imu": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        "residual_rms_rad_s": 0.05, "pairs": 20,
    })
    timing = write_yaml(tmp_path, "timing.yaml", {
        "readout_time_ms": 8.0, "readout_direction": "top_to_bottom",
        "exposure_time_available": True,
    })
    record = record_lib.build_record(
        camera_info=camera_info, camera_calibration=camera_sidecar,
        imu=imu, camera_imu=camera_imu, timing=timing, version="calib-test-v1")
    assert record["schema_version"] == "robot-calibration-v1"
    assert record["calibration_version"] == "calib-test-v1"
    assert record["camera"]["K_stab"] == [1000.0, 0.0, 768.0, 0.0, 1000.0, 432.0, 0.0, 0.0, 1.0]
    assert record["camera"]["rms_reprojection_px"] == 0.42
    complete, missing = record_lib.validate_record(record)
    assert complete, missing
    assert record_lib.summary(record)["missing_fields"] == []


def test_build_overlay_on_legacy_base_record(tmp_path):
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
    legacy_path = os.path.join(repo_root, "tools", "webrtc", "media", "eis_calibration_record.json")
    legacy = record_lib.load_yaml_file(legacy_path)
    complete, missing = record_lib.validate_record(legacy)
    assert not complete
    for field in ("camera_intrinsics.K", "camera_intrinsics.D", "K_stab",
                  "R_optical_imu", "time_offset_sec", "readout_time_ms",
                  "readout_direction", "per_frame_exposure_time"):
        assert field in missing
    imu = write_yaml(tmp_path, "imu_calibration.yaml", {
        "gyro_bias_dps": [9.0, 8.0, 7.0],
        "accel_bias_mps2": [0.0, 0.0, 0.0],
        "accel_scale": [1.0, 1.0, 1.0],
    })
    record = record_lib.build_record(base=legacy, imu=imu, version="calib-base-v2")
    assert record["calibration_version"] == "calib-base-v2"
    assert record["imu"]["gyro_bias_dps"] == [9.0, 8.0, 7.0]
    complete, missing = record_lib.validate_record(record)
    assert not complete
    assert "camera_intrinsics.K" in missing


def test_auto_version_is_content_bound_and_rotation_is_validated(tmp_path):
    imu = write_yaml(tmp_path, "imu_calibration.yaml", {"gyro_bias_dps": [1.0, 2.0, 3.0]})
    first = record_lib.build_record(imu=imu)
    second = record_lib.build_record(imu=imu)
    assert first["calibration_version"].endswith(first["calibration_version"].split("-")[-1])
    assert first["calibration_version"].split("-")[-1] == second["calibration_version"].split("-")[-1]
    assert len(first["calibration_version"].split("-")[-1]) == 8

    bad = dict(first)
    bad["camera_imu"] = {
        "R_optical_imu": [2.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        "time_offset_sec": 0.0,
    }
    complete, missing = record_lib.validate_record(bad)
    assert not complete
    assert "R_optical_imu" in missing


def test_extrinsics_fallback_and_sync_offset_alias(tmp_path):
    data = {
        "calibration_version": "axis-test",
        "camera_imu": {
            "sync_time_offset_sec": 0.012,
            "optical_rpy_rad": [-1.5707963267948966, 0.0, -1.5707963267948966],
            "axis_rotation": [0.0, 0.0, 1.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0],
        },
    }
    fields = record_lib.extract_fields(data)
    assert fields["time_offset_sec"] == 0.012
    assert record_lib.is_rotation(fields["R_optical_imu"])
    assert fields["optical_rpy_rad"][0] == -1.5707963267948966

    camera_imu = write_yaml(tmp_path, "camera_imu.yaml", {
        "time_offset_sec": 0.02,
        "R_optical_imu": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        "optical_rpy_rad": [-1.5707963267948966, 0.0, -1.5707963267948966],
        "axis_rotation": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
    })
    record = record_lib.build_record(camera_imu=camera_imu, version="camimu-test")
    assert record["camera_imu"]["optical_rpy_rad"][0] == -1.5707963267948966
    assert record["imu"]["axis_rotation"] == [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
