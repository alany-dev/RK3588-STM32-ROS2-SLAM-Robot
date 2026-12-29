#!/usr/bin/env python3
"""Ticket 22 board fault-injection acceptance (AV node + ROS diagnostics).

Runs the real robot_webrtc_av binary with the RK3588 camera / MPP / RGA stack,
injects MPP, capture-DMABUF and RGA faults through the debug-only
/robot_webrtc/av/fault_injection topic (enabled by fault_injection_enabled),
exercises manual hold/retry through /robot_webrtc/av/degradation_command, and
records switch / fallback-first-frame / recovery timings from /diagnostics.
It also runs short configuration-fault profiles for audio plughw/disabled, ISP
3a, EIS bypass and RKNN disabled status.  Results are written as JSON evidence.
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
import threading
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from diagnostic_msgs.msg import DiagnosticArray

SCHEMA = 'ticket22-fault-injection-acceptance-v1'
REASONS = (
    'capture_v4l2_mmap', 'isp_3a_unavailable', 'rga_cpu_fallback',
    'eis_bypassed', 'encode_sw_fallback', 'ai_disabled', 'ai_degraded',
    'audio_plughw', 'audio_half_duplex', 'audio_disabled', 'av_offline',
)


def parse_entries(values):
    try:
        count = int(values.get('degrade.count', '0'))
    except ValueError:
        count = 0
    entries = []
    for i in range(min(count, 32)):
        prefix = f'degrade.{i}.'
        reason = values.get(prefix + 'reason', '')
        if not reason:
            continue
        entry = {
            'reason': reason,
            'service': values.get(prefix + 'service', ''),
            'since_ts': int(values.get(prefix + 'since_ts', '0') or 0),
            'last_error': values.get(prefix + 'last_error', ''),
            'recovery_action': values.get(prefix + 'recovery_action', ''),
            'manual_hold': values.get(prefix + 'manual_hold', 'false') == 'true',
        }
        entries.append(entry)
    return entries


class Probe(Node):
    def __init__(self):
        super().__init__('t22_fault_probe')
        self.lock = threading.Lock()
        self.values = {}
        self.diag_count = 0
        self.last_diag = 0.0
        self.control_states = 0
        self.create_subscription(
            DiagnosticArray, '/diagnostics', self._on_diag, 50)
        control_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(
            String, '/robot_webrtc/control_state', self._on_control, control_qos)
        self.fault_pub = self.create_publisher(
            String, '/robot_webrtc/av/fault_injection', 10)
        self.action_pub = self.create_publisher(
            String, '/robot_webrtc/av/degradation_command', 10)

    def _on_diag(self, message):
        for status in message.status:
            if status.name != 'robot_webrtc_av':
                continue
            values = {kv.key: kv.value for kv in status.values}
            with self.lock:
                self.values = values
                self.diag_count += 1
                self.last_diag = time.monotonic()

    def _on_control(self, _message):
        with self.lock:
            self.control_states += 1

    def snapshot(self):
        with self.lock:
            raw = dict(self.values)
            return {
                'raw': raw,
                'entries': parse_entries(raw),
                'diag_count': self.diag_count,
                'control_states': self.control_states,
            }

    def wait(self, predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            snap = self.snapshot()
            if predicate(snap):
                return snap
        snap = self.snapshot()
        raise TimeoutError(
            f'timed out waiting for {label}; raw={snap["raw"]}')

    def send_fault(self, target):
        message = String()
        message.data = json.dumps({'target': target})
        self.fault_pub.publish(message)

    def send_action(self, action, service):
        message = String()
        message.data = json.dumps({'action': action, 'service': service})
        self.action_pub.publish(message)


def write_params(directory, name, params):
    path = Path(directory) / f'{name}.yaml'
    lines = ['robot_webrtc_av:', '  ros__parameters:']
    for key, value in params.items():
        if isinstance(value, bool):
            rendered = 'true' if value else 'false'
        elif isinstance(value, (int, float)):
            rendered = str(value)
        else:
            rendered = json.dumps(str(value))
        lines.append(f'    {key}: {rendered}')
    path.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    return path


def start_node(executable, params_path, log_path, env):
    log = open(log_path, 'w', encoding='utf-8')
    process = subprocess.Popen(
        ['ros2', 'run', 'robot_webrtc', executable,
         '--ros-args', '--params-file', str(params_path)],
        env=env, stdout=log, stderr=subprocess.STDOUT,
        start_new_session=True)
    return process, log


def start_av(params_path, log_path, env):
    log = open(log_path, 'w', encoding='utf-8')
    process = subprocess.Popen(
        ['ros2', 'run', 'robot_webrtc', 'robot_webrtc_av',
         '--ros-args', '--params-file', str(params_path)],
        env=env, stdout=log, stderr=subprocess.STDOUT,
        start_new_session=True)
    return process, log


def runtime_env(domain_id):
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(domain_id)
    # Board libdatachannel lives in /home/cat/local/lib (not in ldconfig).
    local_lib = '/home/cat/local/lib'
    parts = [part for part in env.get('LD_LIBRARY_PATH', '').split(':') if part]
    if os.path.isdir(local_lib) and local_lib not in parts:
        parts.append(local_lib)
    env['LD_LIBRARY_PATH'] = ':'.join(parts)
    return env


def stop_process(process, log):
    if process is None:
        return
    try:
        if process.poll() is None:
            os.killpg(os.getpgid(process.pid), signal.SIGTERM)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(os.getpgid(process.pid), signal.SIGKILL)
                process.wait(timeout=5)
    finally:
        log.close()


def proc_metrics(pid):
    try:
        status = Path(f'/proc/{pid}/status').read_text(encoding='utf-8')
        rss_kb = 0
        for line in status.splitlines():
            if line.startswith('VmRSS:'):
                rss_kb = int(line.split()[1])
        fd_count = len(os.listdir(f'/proc/{pid}/fd'))
        return {'rss_kb': rss_kb, 'fds': fd_count}
    except Exception as error:
        return {'error': str(error)}


def has_entry(snap, reason, service=None, manual_hold=None):
    for entry in snap['entries']:
        if entry['reason'] != reason:
            continue
        if service is not None and entry['service'] != service:
            continue
        if manual_hold is not None and entry['manual_hold'] != manual_hold:
            continue
        return entry
    return None


def service_status(snap, name):
    return snap['raw'].get(f'degrade.services.{name}', '')


def int_value(snap, key, default=0):
    try:
        return int(snap['raw'].get(key, default))
    except ValueError:
        return default


def run_video_matrix(probe, directory, env, args, result):
    params = {
        'robot_id': 't22',
        'streaming': False,
        'perception_enabled': False,
        'eis_enabled': False,
        'audio_enabled': False,
        'capture_enabled': True,
        'video_device': '/dev/video11',
        'dma_heap': '/dev/dma_heap/cma',
        'width': 1920,
        'height': 1080,
        'max_fps': 30,
        'encode_enabled': True,
        'fault_injection_enabled': True,
        'isp_process_name': 'rkaiq_3A_server',
        'isp_service_name': 'rkaiq_3A.service',
    }
    params_path = write_params(directory, 'video', params)
    log_path = Path(directory) / 'video.log'
    data_params = {
        'robot_id': 't22',
        'streaming': False,
        'telemetry_board_health_enabled': False,
        'nav2_actions_enabled': False,
    }
    data_params_path = write_params(directory, 'control_data', data_params)
    data_log_path = Path(directory) / 'data.log'
    data_process, data_log = start_node(
        'robot_webrtc_data', data_params_path, data_log_path, env)
    process, log = start_av(params_path, log_path, env)
    checks = result.setdefault('video_matrix', {})
    try:
        snap = probe.wait(
            lambda s: service_status(s, 'capture') == 'ok' and
            service_status(s, 'mpp') == 'ok' and
            int_value(s, 'encode.frames_encoded') >= 5,
            30, 'video baseline capture+encode')
        base_frames = int_value(snap, 'encode.frames_encoded')
        base_accepted = int_value(snap, 'capture.frames_accepted')
        checks['baseline'] = {
            'capture': service_status(snap, 'capture'),
            'rga': service_status(snap, 'rga'),
            'mpp': service_status(snap, 'mpp'),
            'encoder': snap['raw'].get('encode.encoder', ''),
            'frames_encoded': base_frames,
        }
        metrics_before = proc_metrics(process.pid)

        # MPP runtime failure -> software H.264.
        t0 = time.monotonic()
        probe.send_fault('mpp')
        snap = probe.wait(
            lambda s: service_status(s, 'mpp') == 'degraded' and
            has_entry(s, 'encode_sw_fallback', 'mpp') is not None and
            s['raw'].get('encode.fallback_active') == 'true',
            10, 'MPP fallback switch')
        switch_ms = (time.monotonic() - t0) * 1000.0
        snap = probe.wait(
            lambda s: s['raw'].get('encode.encoder') == 'x264' and
            int_value(s, 'encode.frames_encoded') > base_frames,
            10, 'MPP fallback first frame')
        first_ms = (time.monotonic() - t0) * 1000.0
        checks['mpp'] = {
            'switch_ms': round(switch_ms, 1),
            'fallback_first_frame_ms': round(first_ms, 1),
            'encoder': snap['raw'].get('encode.encoder'),
            'width': int_value(snap, 'encode.width'),
            'height': int_value(snap, 'encode.height'),
            'fps': int_value(snap, 'encode.fps'),
            'bitrate_bps': int_value(snap, 'encode.bitrate_bps'),
            'reason': has_entry(snap, 'encode_sw_fallback', 'mpp'),
        }
        if switch_ms > 1500.0:
            result['errors'].append(f'MPP switch {switch_ms:.1f} ms > 1500 ms')
        if first_ms > 5000.0:
            result['errors'].append(f'MPP fallback first frame {first_ms:.1f} ms > 5000 ms')

        # RGA failure while x264 fallback is scaling -> CPU scaler, then retry.
        t0 = time.monotonic()
        probe.send_fault('rga')
        snap = probe.wait(
            lambda s: service_status(s, 'rga') == 'degraded' and
            has_entry(s, 'rga_cpu_fallback', 'rga') is not None and
            s['raw'].get('encode.scaler_fallback') == 'true',
            10, 'RGA CPU fallback')
        switch_ms = (time.monotonic() - t0) * 1000.0
        rga_reason = has_entry(snap, 'rga_cpu_fallback', 'rga')
        base_rga_frames = int_value(snap, 'encode.frames_encoded')
        snap = probe.wait(
            lambda s: int_value(s, 'encode.frames_encoded') > base_rga_frames,
            10, 'RGA CPU fallback frames')
        first_ms = (time.monotonic() - t0) * 1000.0
        t0_retry = time.monotonic()
        probe.send_action('retry', 'rga')
        snap = probe.wait(
            lambda s: service_status(s, 'rga') == 'ok' and
            s['raw'].get('encode.scaler_fallback') == 'false',
            10, 'RGA recovery')
        checks['rga'] = {
            'switch_ms': round(switch_ms, 1),
            'fallback_frame_ms': round(first_ms, 1),
            'retry_recovery_ms': round((time.monotonic() - t0_retry) * 1000.0, 1),
            'reason': rga_reason,
        }
        if switch_ms > 1500.0:
            result['errors'].append(f'RGA switch {switch_ms:.1f} ms > 1500 ms')

        # Manual hold then retry primary.
        probe.send_action('hold', 'mpp')
        snap = probe.wait(
            lambda s: has_entry(
                s, 'encode_sw_fallback', 'mpp', manual_hold=True) is not None and
            s['raw'].get('encode.manual_hold') == 'true',
            5, 'MPP manual hold')
        t0 = time.monotonic()
        probe.send_action('retry', 'mpp')
        snap = probe.wait(
            lambda s: service_status(s, 'mpp') == 'ok' and
            s['raw'].get('encode.fallback_active') == 'false' and
            s['raw'].get('encode.encoder') == 'mpp',
            10, 'MPP primary recovery')
        checks['mpp']['retry_recovery_ms'] = round((time.monotonic() - t0) * 1000.0, 1)

        # Capture DMABUF failure -> V4L2 MMAP + CPU copy.
        t0 = time.monotonic()
        probe.send_fault('capture')
        snap = probe.wait(
            lambda s: service_status(s, 'capture') == 'degraded' and
            has_entry(s, 'capture_v4l2_mmap', 'capture') is not None and
            s['raw'].get('capture.mode') == 'mmap',
            10, 'capture MMAP fallback')
        switch_ms = (time.monotonic() - t0) * 1000.0
        snap = probe.wait(
            lambda s: s['raw'].get('capture.mode') == 'mmap' and
            int_value(s, 'capture.frames_accepted') > base_accepted,
            10, 'capture fallback first frame')
        first_ms = (time.monotonic() - t0) * 1000.0
        checks['capture'] = {
            'switch_ms': round(switch_ms, 1),
            'fallback_first_frame_ms': round(first_ms, 1),
            'mode': snap['raw'].get('capture.mode'),
            'reason': has_entry(snap, 'capture_v4l2_mmap', 'capture'),
        }
        if switch_ms > 3000.0:
            result['errors'].append(f'capture switch {switch_ms:.1f} ms > 3000 ms')
        if first_ms > 5000.0:
            result['errors'].append(f'capture first frame {first_ms:.1f} ms > 5000 ms')

        probe.send_action('hold', 'capture')
        probe.wait(
            lambda s: has_entry(
                s, 'capture_v4l2_mmap', 'capture', manual_hold=True) is not None,
            5, 'capture manual hold')
        t0 = time.monotonic()
        probe.send_action('retry', 'capture')
        snap = probe.wait(
            lambda s: service_status(s, 'capture') == 'ok' and
            s['raw'].get('capture.mode') == 'dmabuf',
            10, 'capture primary recovery')
        checks['capture']['retry_recovery_ms'] = round(
            (time.monotonic() - t0) * 1000.0, 1)

        checks['control_chain'] = {
            'control_states_seen': snap['control_states'],
            'process_alive': process.poll() is None,
            'data_alive': data_process.poll() is None,
            'data_pid': data_process.pid,
            'note': 'Data/control runs as its own process and keeps the latched '
                    'control_state during every AV media fault',
        }
        if process.poll() is not None:
            result['errors'].append('AV node exited during fault matrix')
        if data_process.poll() is not None:
            result['errors'].append('Data node exited during AV fault matrix')
        if snap['control_states'] < 1:
            result['errors'].append('control_state was not received from Data')

        if args.soak_seconds > 0:
            soak_start = time.monotonic()
            samples = []
            frames_start = int_value(probe.snapshot(), 'encode.frames_encoded')
            while time.monotonic() - soak_start < args.soak_seconds:
                rclpy.spin_once(probe, timeout_sec=1.0)
                sample = proc_metrics(process.pid)
                sample['t_s'] = round(time.monotonic() - soak_start, 1)
                sample['frames_encoded'] = int_value(
                    probe.snapshot(), 'encode.frames_encoded')
                samples.append(sample)
                if process.poll() is not None:
                    result['errors'].append('AV node exited during soak')
                    break
            final = proc_metrics(process.pid)
            checks['soak'] = {
                'seconds': round(time.monotonic() - soak_start, 1),
                'samples': len(samples),
                'rss_kb_start': metrics_before.get('rss_kb'),
                'rss_kb_end': final.get('rss_kb'),
                'fds_start': metrics_before.get('fds'),
                'fds_end': final.get('fds'),
                'frames_encoded_delta': int_value(
                    probe.snapshot(), 'encode.frames_encoded') - frames_start,
                'first_sample': samples[:1],
                'last_sample': samples[-1:],
            }
    finally:
        stop_process(process, log)
        stop_process(data_process, data_log)
        checks['log_tail'] = '\n'.join(
            log_path.read_text(encoding='utf-8', errors='replace').splitlines()[-8:])


def run_degraded_profile(probe, directory, env, name, params, predicate,
                         reason, service, actions=True):
    params = dict(params)
    params.setdefault('robot_id', 't22')
    params.setdefault('streaming', False)
    params.setdefault('perception_enabled', False)
    params.setdefault('eis_enabled', False)
    params.setdefault('audio_enabled', False)
    params.setdefault('encode_enabled', False)
    params.setdefault('capture_enabled', False)
    params.setdefault('fault_injection_enabled', False)
    params_path = write_params(directory, name, params)
    log_path = Path(directory) / f'{name}.log'
    process, log = start_av(params_path, log_path, env)
    out = {}
    try:
        snap = probe.wait(
            lambda s: predicate(s), 15, f'{name} degraded status')
        entry = has_entry(snap, reason, service)
        out = {
            'ok': entry is not None,
            'reason': entry,
            'services': {
                key: snap['raw'].get(f'degrade.services.{key}')
                for key in ('capture', 'isp', 'rga', 'eis', 'mpp', 'rknn',
                            'audio', 'webrtc')
            },
        }
        if actions and entry is not None:
            probe.send_action('hold', service)
            snap = probe.wait(
                lambda s: has_entry(s, reason, service, manual_hold=True) is not None,
                5, f'{name} manual hold')
            out['manual_hold'] = True
            probe.send_action('auto', service)
            snap = probe.wait(
                lambda s: has_entry(s, reason, service, manual_hold=False) is not None,
                5, f'{name} auto release')
            out['auto_release'] = True
    except Exception as error:
        out['error'] = str(error)
    finally:
        stop_process(process, log)
    return out


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--work-dir', default='/tmp/t22-fault-injection')
    parser.add_argument('--domain-id', type=int, default=71)
    parser.add_argument('--soak-seconds', type=int, default=0)
    parser.add_argument('--skip-profiles', action='store_true')
    args = parser.parse_args()

    directory = Path(args.work_dir)
    directory.mkdir(parents=True, exist_ok=True)
    env = runtime_env(args.domain_id)
    os.environ['ROS_DOMAIN_ID'] = str(args.domain_id)
    rclpy.init()
    probe = Probe()
    result = {
        'schema': SCHEMA,
        'started_at': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
        'checks': {},
        'profiles': {},
        'errors': [],
    }
    try:
        run_video_matrix(probe, directory, env, args, result)
        if not args.skip_profiles:
            result['profiles']['audio_plughw'] = run_degraded_profile(
                probe, directory, env, 'audio_plughw', {
                    'audio_enabled': True,
                    'audio_device': 'hw:99,0',
                    'audio_fallback_device': 'plughw:0,0',
                    'capture_enabled': False,
                },
                lambda s: service_status(s, 'audio') == 'degraded' and
                has_entry(s, 'audio_plughw', 'audio') is not None,
                'audio_plughw', 'audio')
            result['profiles']['audio_disabled'] = run_degraded_profile(
                probe, directory, env, 'audio_disabled', {
                    'audio_enabled': True,
                    'audio_device': 'hw:99,0',
                    'audio_fallback_device': 'hw:99,1',
                    'capture_enabled': False,
                },
                lambda s: service_status(s, 'audio') == 'disabled' and
                has_entry(s, 'audio_disabled', 'audio') is not None,
                'audio_disabled', 'audio')
            result['profiles']['isp'] = run_degraded_profile(
                probe, directory, env, 'isp', {
                    'capture_enabled': True,
                    'video_device': '/dev/video11',
                    'isp_process_name': 'missing_rkaiq_t22',
                    'isp_service_name': 'missing_rkaiq_t22.service',
                },
                lambda s: service_status(s, 'isp') == 'degraded' and
                has_entry(s, 'isp_3a_unavailable', 'isp') is not None and
                int_value(s, 'isp.restart_attempts') >= 1,
                'isp_3a_unavailable', 'isp')
            result['profiles']['eis'] = run_degraded_profile(
                probe, directory, env, 'eis', {
                    'capture_enabled': True,
                    'video_device': '/dev/video11',
                    'eis_enabled': True,
                },
                lambda s: service_status(s, 'eis') == 'degraded' and
                has_entry(s, 'eis_bypassed', 'eis') is not None,
                'eis_bypassed', 'eis')
            result['profiles']['rknn'] = run_degraded_profile(
                probe, directory, env, 'rknn', {
                    'capture_enabled': True,
                    'video_device': '/dev/video11',
                    'perception_enabled': True,
                    'perception_seg_model':
                        '/nonexistent/t22-seg.rknn',
                    'perception_depth_model':
                        '/nonexistent/t22-depth.rknn',
                },
                lambda s: service_status(s, 'rknn') == 'disabled' and
                has_entry(s, 'ai_disabled', 'rknn') is not None,
                'ai_disabled', 'rknn', actions=False)
    except Exception as error:
        result['errors'].append(str(error))
    finally:
        probe.destroy_node()
        rclpy.shutdown()
        result['finished_at'] = time.strftime(
            '%Y-%m-%dT%H:%M:%SZ', time.gmtime())
        Path(args.output).parent.mkdir(parents=True, exist_ok=True)
        Path(args.output).write_text(
            json.dumps(result, ensure_ascii=False, indent=2) + '\n',
            encoding='utf-8')
    print(json.dumps({
        'output': args.output,
        'errors': result['errors'],
        'video_matrix': result.get('video_matrix', {}),
        'profiles': result['profiles'],
    }, ensure_ascii=False, indent=2))
    return 1 if result['errors'] else 0


if __name__ == '__main__':
    sys.exit(main())
