#!/usr/bin/env python3
"""Ticket 23 board acceptance: robot_calibration + AV calibration/debug mode.

Run on the RK3588 board after sourcing ROS 2 Jazzy and the synced workspace:

  source /opt/ros/jazzy/setup.bash
  source /home/cat/work/robot-webrtc/install/setup.bash
  export LD_LIBRARY_PATH=/home/cat/.local/lib:/home/cat/local/lib:$LD_LIBRARY_PATH
  python3 tools/webrtc/ticket23/calibration_acceptance.py \
    --workspace /home/cat/work/robot-webrtc \
    --output tools/webrtc/ticket23/results/calibration_board.json
"""
import argparse
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import traceback

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import Image, Imu

import yaml


class Monitor:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('ticket23_calibration_acceptance')
        self.diag = {}
        self.diag_seen = 0
        self.image_count = 0
        self.imu_count = 0
        self.imu_stamps = []
        self.camera_info = None
        self.node.create_subscription(
            DiagnosticArray, '/diagnostics', self.on_diag, 20)
        self.node.create_subscription(
            Image, '/robot_webrtc/av/image_raw', self.on_image, 5)
        self.node.create_subscription(
            Imu, '/robot_webrtc/av/imu_debug', self.on_imu, 200)
        from sensor_msgs.msg import CameraInfo
        self.node.create_subscription(
            CameraInfo, '/robot_webrtc/av/camera_info', self.on_camera_info, 5)

    def on_diag(self, message):
        for status in message.status:
            if status.name != 'robot_webrtc_av':
                continue
            values = {kv.key: kv.value for kv in status.values}
            self.diag = values
            self.diag_seen += 1

    def on_image(self, message):
        self.image_count += 1

    def on_imu(self, message):
        self.imu_count += 1
        self.imu_stamps.append(message.header.stamp.sec + message.header.stamp.nanosec * 1e-9)

    def on_camera_info(self, message):
        self.camera_info = {
            'width': message.width,
            'height': message.height,
            'k': list(message.k),
            'd': list(message.d),
            'frame_id': message.header.frame_id,
        }

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def wait_diag(self, predicate, timeout=25.0):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if predicate(self.diag):
                return True
        return False

    def reset_counts(self):
        self.image_count = 0
        self.imu_count = 0
        self.imu_stamps = []

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()


def wait_av_stopped(monitor, timeout=15.0, lock_path='/tmp/robot_webrtc_av.lock'):
    import fcntl
    deadline = time.time() + timeout
    lock_free = False
    publishers = 1
    while time.time() < deadline:
        rclpy.spin_once(monitor.node, timeout_sec=0.1)
        lock_free = True
        try:
            fd = os.open(lock_path, os.O_RDWR | os.O_CREAT, 0o666)
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                fcntl.flock(fd, fcntl.LOCK_UN)
            except OSError:
                lock_free = False
            finally:
                os.close(fd)
        except OSError:
            lock_free = False
        publishers = monitor.node.count_publishers('/robot_webrtc/av/imu_debug')
        if lock_free and publishers == 0:
            break
    return {'lock_free': lock_free, 'imu_debug_publishers': publishers}


def run_command(args, timeout=120, cwd=None):
    started = time.time()
    result = subprocess.run(
        args, capture_output=True, text=True, timeout=timeout, cwd=cwd)
    return {
        'command': args,
        'exit_code': result.returncode,
        'stdout': result.stdout[-4000:],
        'stderr': result.stderr[-4000:],
        'duration_s': round(time.time() - started, 2),
    }


def start_launch(args, log_path):
    log_file = open(log_path, 'w', encoding='utf-8')
    process = subprocess.Popen(
        args, stdout=log_file, stderr=subprocess.STDOUT,
        start_new_session=True)
    return process, log_file


def stop_launch(process, log_file):
    if process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=12)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait(timeout=5)
    log_file.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--workspace', default='/home/cat/work/robot-webrtc')
    parser.add_argument('--output', default='')
    parser.add_argument('--imu-seconds', type=float, default=10.0)
    parser.add_argument('--calibration-dir', default=os.path.expanduser('~/robot-calibration'))
    args = parser.parse_args()

    workspace = args.workspace
    work_dir = tempfile.mkdtemp(prefix='t23-calibration-')
    calibration_dir = os.path.join(work_dir, 'robot-calibration')
    os.makedirs(calibration_dir, exist_ok=True)
    checks = {}
    commands = []
    errors = []
    monitor = Monitor()
    process = None
    log_file = None

    def check(name, condition, detail=''):
        checks[name] = {'ok': bool(condition), 'detail': detail}
        if not condition:
            errors.append(f'{name}: {detail}')
        return bool(condition)

    try:
        # 1) Start AV calibration/debug mode (no runtime AV running).
        log1 = os.path.join(work_dir, 'calibration_launch.log')
        process, log_file = start_launch(
            ['ros2', 'launch', 'robot_webrtc', 'calibration.launch.py'],
            log1)
        ok = monitor.wait_diag(
            lambda d: d.get('calibration.mode') == 'true', timeout=25.0)
        check('calibration_mode_started', ok, str(monitor.diag.get('calibration.error', '')))
        check('calibration_mode_flag', monitor.diag.get('calibration.mode') == 'true',
              monitor.diag.get('calibration.mode', ''))
        check('calibration_uncalibrated_version',
              monitor.diag.get('calibration.version') == 'uncalibrated',
              monitor.diag.get('calibration.version', ''))

        # 2) Topics are published only while subscribers exist.
        monitor.reset_counts()
        monitor.spin(3.0)
        check('image_raw_published', monitor.image_count > 0,
              f'{monitor.image_count} frames in 3 s')
        check('imu_debug_published', monitor.imu_count > 50,
              f'{monitor.imu_count} samples in 3 s')
        check('camera_info_published', monitor.camera_info is not None,
              json.dumps(monitor.camera_info or {}))
        rate = 0.0
        if len(monitor.imu_stamps) >= 2:
            span = monitor.imu_stamps[-1] - monitor.imu_stamps[0]
            if span > 0:
                rate = (len(monitor.imu_stamps) - 1) / span
        check('imu_debug_rate', rate >= 100.0, f'{rate:.1f} Hz')

        # 3) Tool self-tests (no camera/board motion needed).
        self_test_camera = run_command([
            'ros2', 'run', 'robot_calibration', 'calibrate_camera.py',
            '--self-test', '--output', os.path.join(calibration_dir, 'camera_info.yaml')])
        commands.append(self_test_camera)
        check('calibrate_camera_self_test', self_test_camera['exit_code'] == 0,
              self_test_camera['stdout'][-500:] + self_test_camera['stderr'][-500:])
        self_test_imu = run_command([
            'ros2', 'run', 'robot_calibration', 'calibrate_camera_imu.py',
            '--self-test'])
        commands.append(self_test_imu)
        check('calibrate_camera_imu_self_test', self_test_imu['exit_code'] == 0,
              self_test_imu['stdout'][-500:] + self_test_imu['stderr'][-500:])

        # 4) Real IMU static calibration from /robot_webrtc/av/imu_debug.
        imu_yaml = os.path.join(calibration_dir, 'imu_calibration.yaml')
        imu_cal = run_command([
            'ros2', 'run', 'robot_calibration', 'calibrate_imu.py',
            '--mode', 'static', '--seconds', str(args.imu_seconds),
            '--output', imu_yaml], timeout=args.imu_seconds + 60)
        commands.append(imu_cal)
        check('calibrate_imu_static', imu_cal['exit_code'] == 0,
              imu_cal['stdout'][-600:] + imu_cal['stderr'][-600:])
        imu_data = {}
        if os.path.isfile(imu_yaml):
            with open(imu_yaml, 'r', encoding='utf-8') as handle:
                imu_data = yaml.safe_load(handle) or {}
        check('imu_calibration_yaml', len(imu_data.get('gyro_bias_dps', [])) == 3,
              json.dumps(imu_data, ensure_ascii=False)[:800])
        if imu_data.get('rate_hz'):
            check('imu_calibration_rate', imu_data['rate_hz'] >= 100.0,
                  f"{imu_data['rate_hz']:.1f} Hz")

        # 5) Build versioned calibration YAML (legacy base + new IMU YAML).
        calibration_yaml = os.path.join(calibration_dir, 'calibration.yaml')
        version = time.strftime('t23-%Y%m%dT%H%M%SZ', time.gmtime())
        legacy_record = os.path.join(
            workspace, 'tools', 'webrtc', 'media', 'eis_calibration_record.json')
        build = run_command([
            'ros2', 'run', 'robot_calibration', 'build_calibration_record.py',
            '--base-record', legacy_record,
            '--imu', imu_yaml,
            '--version', version,
            '--output', calibration_yaml])
        commands.append(build)
        check('build_calibration_record', build['exit_code'] == 0,
              build['stdout'][-800:] + build['stderr'][-800:])
        show = run_command([
            'ros2', 'run', 'robot_calibration', 'show_calibration.py',
            calibration_yaml, '--json'])
        commands.append(show)
        record_summary = {}
        if show['exit_code'] == 0:
            try:
                record_summary = json.loads(show['stdout'])
            except json.JSONDecodeError:
                record_summary = {}
        check('calibration_yaml_version', record_summary.get('calibration_version') == version,
              json.dumps(record_summary, ensure_ascii=False))
        check('calibration_yaml_incomplete_expected',
              record_summary.get('complete') is False and
              'per_frame_exposure_time' in record_summary.get('missing_fields', []),
              json.dumps(record_summary.get('missing_fields', [])))
        record = {}
        if os.path.isfile(calibration_yaml):
            with open(calibration_yaml, 'r', encoding='utf-8') as handle:
                record = yaml.safe_load(handle) or {}
        # Persist the calibrated artifacts into the durable calibration directory.
        os.makedirs(args.calibration_dir, exist_ok=True)
        persistent_calibration = os.path.join(args.calibration_dir, 'calibration.yaml')
        persistent_imu = os.path.join(args.calibration_dir, 'imu_calibration.yaml')
        shutil.copy2(calibration_yaml, persistent_calibration)
        if os.path.isfile(imu_yaml):
            shutil.copy2(imu_yaml, persistent_imu)
        check('calibration_persisted',
              os.path.isfile(persistent_calibration) and os.path.isfile(persistent_imu),
              args.calibration_dir)
        check('calibration_yaml_imu_overlay',
              record.get('imu', {}).get('gyro_bias_dps') == imu_data.get('gyro_bias_dps'),
              json.dumps(record.get('imu', {}), ensure_ascii=False))

        # 6) Device lock: second AV cannot start while calibration mode holds it.
        second = run_command([
            'ros2', 'run', 'robot_webrtc', 'robot_webrtc_av',
            '--ros-args', '-p', 'calibration_mode:=true',
            '-p', 'capture_enabled:=false', '-p', 'encode_enabled:=false',
            '-p', 'streaming:=false', '-p', 'audio_enabled:=false',
            '-p', 'perception_enabled:=false'],
            timeout=15)
        commands.append(second)
        check('device_lock_rejects_second_av',
              second['exit_code'] != 0 and 'device lock is held' in second['stderr'],
              f"exit={second['exit_code']} stderr={second['stderr'][-400:]}")
        stop_launch(process, log_file)
        process = None
        stopped_after_lock = wait_av_stopped(monitor)
        check('calibration_av_stopped_before_restart',
              stopped_after_lock['lock_free'], json.dumps(stopped_after_lock))

        # 7) Restart calibration mode loading the generated YAML: version visible.
        log2 = os.path.join(work_dir, 'calibration_launch_with_record.log')
        process, log_file = start_launch(
            ['ros2', 'launch', 'robot_webrtc', 'calibration.launch.py',
             'calibration_file:=' + calibration_yaml],
            log2)
        ok = monitor.wait_diag(
            lambda d: d.get('calibration.loaded') == 'true' and
            d.get('calibration.version') == version, timeout=25.0)
        check('calibration_record_loaded', ok,
              f"loaded={monitor.diag.get('calibration.loaded')} "
              f"version={monitor.diag.get('calibration.version')} "
              f"error={monitor.diag.get('calibration.error')}")
        check('calibration_version_visible',
              monitor.diag.get('calibration.version') == version,
              monitor.diag.get('calibration.version', ''))
        check('calibration_missing_fields_visible',
              'per_frame_exposure_time' in monitor.diag.get('calibration.missing_fields', ''),
              monitor.diag.get('calibration.missing_fields', ''))
        monitor.reset_counts()
        monitor.spin(2.0)
        check('calibration_record_mode_image', monitor.image_count > 0,
              f'{monitor.image_count} frames')
        stop_launch(process, log_file)
        process = None
        stopped_before_runtime = wait_av_stopped(monitor)
        check('calibration_av_stopped_before_runtime',
              stopped_before_runtime['lock_free'] and
              stopped_before_runtime['imu_debug_publishers'] == 0,
              json.dumps(stopped_before_runtime))

        # 8) Runtime mode must not advertise /robot_webrtc/av/imu_debug.
        runtime_lock = os.path.join(work_dir, 'runtime_av.lock')
        log3 = os.path.join(work_dir, 'runtime_av.log')
        process, log_file = start_launch([
            'ros2', 'run', 'robot_webrtc', 'robot_webrtc_av',
            '--ros-args',
            '-p', 'capture_enabled:=false',
            '-p', 'encode_enabled:=false',
            '-p', 'streaming:=false',
            '-p', 'audio_enabled:=false',
            '-p', 'perception_enabled:=false',
            '-p', 'image_publish_fps:=0.0',
            '-p', 'device_lock_file:=' + runtime_lock,
        ], log3)
        ok = monitor.wait_diag(
            lambda d: d.get('calibration.mode') == 'false', timeout=20.0)
        check('runtime_mode_started', ok, str(monitor.diag.get('calibration.error', '')))
        deadline = time.time() + 10.0
        publishers = monitor.node.count_publishers('/robot_webrtc/av/imu_debug')
        while publishers > 0 and time.time() < deadline:
            rclpy.spin_once(monitor.node, timeout_sec=0.1)
            publishers = monitor.node.count_publishers('/robot_webrtc/av/imu_debug')
        check('runtime_no_imu_debug_publisher',
              publishers == 0,
              f'publishers={publishers}')
        check('runtime_calibration_version_param',
              monitor.diag.get('calibration.version') == 'uncalibrated',
              monitor.diag.get('calibration.version', ''))
        stop_launch(process, log_file)
        process = None

        result = {
            'schema': 'ticket23-calibration-acceptance-v1',
            'workspace': workspace,
            'calibration_version': version,
            'calibration_file': persistent_calibration,
            'calibration_summary': record_summary,
            'imu_calibration': imu_data,
            'checks': checks,
            'commands': commands,
            'errors': errors,
            'passed': not errors,
        }
    except Exception as error:  # noqa: BLE001
        errors.append('exception: ' + repr(error))
        result = {
            'schema': 'ticket23-calibration-acceptance-v1',
            'workspace': workspace,
            'checks': checks,
            'commands': commands,
            'errors': errors,
            'traceback': traceback.format_exc(),
            'passed': False,
        }
    finally:
        if process is not None:
            stop_launch(process, log_file)
        monitor.close()
        shutil.rmtree(work_dir, ignore_errors=True)

    text = json.dumps(result, ensure_ascii=False, indent=2)
    if args.output:
        os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
        with open(args.output, 'w', encoding='utf-8') as handle:
            handle.write(text + '\n')
    print(text)
    return 0 if result.get('passed') else 1


if __name__ == '__main__':
    sys.exit(main())