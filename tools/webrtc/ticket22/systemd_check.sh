#!/usr/bin/env bash
# Ticket 22 systemd unit / deployment gate check.
# Static checks always run; with --live (root on the board) the installed
# services are started/stopped/restarted and Data-before-AV ordering is checked.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
UNITS_DIR="${ROOT_DIR}/deploy/board"
OUTPUT=""
LIVE=0
USER_LIVE=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --units-dir) UNITS_DIR="$2"; shift 2 ;;
    --output) OUTPUT="$2"; shift 2 ;;
    --live) LIVE=1; shift ;;
    --user-live) USER_LIVE=1; shift ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done

python3 - "$UNITS_DIR" "$OUTPUT" "$LIVE" "$USER_LIVE" <<'PY'
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

units_dir = Path(sys.argv[1])
output = sys.argv[2]
live = sys.argv[3] == '1'
user_live = sys.argv[4] == '1'
errors = []
checks = {}


def read_unit(name):
    path = units_dir / name
    if not path.is_file():
        errors.append(f'missing unit {path}')
        return {}
    values = {}
    section = ''
    for raw in path.read_text(encoding='utf-8').splitlines():
        line = raw.strip()
        if not line or line.startswith('#'):
            continue
        if line.startswith('[') and line.endswith(']'):
            section = line[1:-1]
            continue
        if '=' in line:
            key, value = line.split('=', 1)
            values[f'{section}.{key}'] = value
    return values


data = read_unit('robot_webrtc_data.service')
av = read_unit('robot_webrtc_av.service')


def require(unit, key, predicate, label, details=None):
    value = unit.get(key, '')
    ok = bool(predicate(value))
    checks[label] = {'key': key, 'value': value, 'ok': ok}
    if not ok:
        errors.append(f'{label}: {key}={value!r} ({details or "requirement"})')


for name, unit in (('data', data), ('av', av)):
    require(unit, 'Service.Restart', lambda v: v == 'on-failure',
            f'{name}.restart_on_failure')
    require(unit, 'Service.RestartSec', lambda v: v == '2',
            f'{name}.restart_sec_2s')
    require(unit, 'Unit.StartLimitIntervalSec', lambda v: v == '60',
            f'{name}.start_limit_interval_60s')
    require(unit, 'Unit.StartLimitBurst', lambda v: v == '5',
            f'{name}.start_limit_burst_5')
    require(unit, 'Service.ExecStart', lambda v: v.endswith(f'run_{name}.sh'),
            f'{name}.exec_start_wrapper')
require(av, 'Service.ExecStartPre',
        lambda v: 'check_ffmpeg_libx264.sh' in v, 'av.ffmpeg_libx264_gate')
require(av, 'Unit.After',
        lambda v: 'robot_webrtc_data.service' in v and 'network-online.target' in v,
        'av.after_includes_data')
require(av, 'Unit.Wants',
        lambda v: 'robot_webrtc_data.service' in v, 'av.wants_includes_data')
if 'robot_webrtc_av.service' in data.get('Unit.After', ''):
    errors.append('data unit must not wait for the AV unit')

# Deployment gate script: must fail closed when libx264 is unavailable.
gate = units_dir / 'check_ffmpeg_libx264.sh'
gate_ok = gate.is_file() and os.access(gate, os.X_OK)
checks['gate.executable'] = {'value': str(gate), 'ok': gate_ok}
if not gate_ok:
    errors.append('check_ffmpeg_libx264.sh missing or not executable')
else:
    env = dict(os.environ)
    result = subprocess.run([str(gate)], env=env, capture_output=True, text=True)
    checks['gate.libx264_present'] = {
        'exit': result.returncode,
        'stderr': result.stderr.strip()[-300:],
        'ok': result.returncode == 0,
    }
    if result.returncode != 0:
        errors.append('deployment gate rejected FFmpeg/libx264: ' +
                      result.stderr.strip()[-200:])

wrappers_ok = True
for name in ('run_av.sh', 'run_data.sh'):
    path = units_dir / name
    ok = path.is_file() and os.access(path, os.X_OK)
    syntax = False
    if ok:
        syntax = subprocess.run(['bash', '-n', str(path)]).returncode == 0
    checks[f'wrap.{name}'] = {'exists': ok, 'syntax': syntax}
    wrappers_ok = wrappers_ok and ok and syntax
if not wrappers_ok:
    errors.append('board wrapper scripts missing, not executable or invalid')

if live:
    if os.geteuid() != 0:
        errors.append('--live requires root on the board')
    else:
        live_checks = {}


        def systemctl(*args):
            return subprocess.run(
                ['systemctl', *args], capture_output=True, text=True)


        def is_active(service):
            return systemctl('is-active', service).stdout.strip() == 'active'


        def show_value(service, prop):
            value = systemctl('show', service, '-p', prop).stdout.strip()
            if '=' in value:
                value = value.rsplit('=', 1)[1].strip()
            return value


        def main_pid(service):
            try:
                return int(show_value(service, 'MainPID'))
            except ValueError:
                return 0


        def wait_active(service, timeout=10.0):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if is_active(service):
                    return True
                time.sleep(0.2)
            return False


        systemctl('daemon-reload')
        systemctl('restart', 'robot_webrtc_data.service', 'robot_webrtc_av.service')
        data_up = wait_active('robot_webrtc_data.service')
        av_up = wait_active('robot_webrtc_av.service')
        live_checks['start_both'] = {'data': data_up, 'av': av_up}
        if not (data_up and av_up):
            errors.append('systemd start failed')
        else:
            data_pid = main_pid('robot_webrtc_data.service')
            av_pid = main_pid('robot_webrtc_av.service')
            data_start = show_value(
                'robot_webrtc_data.service', 'ExecMainStartTimestampMonotonic')
            av_start = show_value(
                'robot_webrtc_av.service', 'ExecMainStartTimestampMonotonic')
            live_checks['pids'] = {'data': data_pid, 'av': av_pid}
            live_checks['data_before_av'] = (
                bool(data_start) and bool(av_start) and
                int(data_start) <= int(av_start))
            live_checks['av_after_data_property'] = (
                'robot_webrtc_data.service' in
                systemctl('show', 'robot_webrtc_av.service', '-p', 'After').stdout)
            if not live_checks['data_before_av']:
                errors.append('Data did not start before AV')
            # Crash AV: systemd restarts it while Data keeps its PID.
            systemctl('kill', '-s', 'SIGABRT', 'robot_webrtc_av.service')
            restarted = False
            new_av_pid = av_pid
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline:
                time.sleep(0.2)
                pid = main_pid('robot_webrtc_av.service')
                if pid > 0 and pid != av_pid and is_active('robot_webrtc_av.service'):
                    new_av_pid = pid
                    restarted = True
                    break
            live_checks['av_auto_restart'] = {
                'active': restarted,
                'old_pid': av_pid,
                'new_pid': new_av_pid,
                'data_pid_unchanged': main_pid(
                    'robot_webrtc_data.service') == data_pid,
            }
            if not restarted or new_av_pid == av_pid:
                errors.append('AV did not auto-restart after crash')
            if not live_checks['av_auto_restart']['data_pid_unchanged']:
                errors.append('Data restarted when AV crashed')
            # Manual stop must stay stopped (Restart=on-failure does not
            # restart a clean stop); start brings it back.
            systemctl('stop', 'robot_webrtc_av.service')
            time.sleep(1.0)
            live_checks['stop_stays_stopped'] = not is_active(
                'robot_webrtc_av.service')
            if not live_checks['stop_stays_stopped']:
                errors.append('AV restarted after manual stop')
            systemctl('start', 'robot_webrtc_av.service')
            live_checks['start_again'] = wait_active('robot_webrtc_av.service')
            if not live_checks['start_again']:
                errors.append('AV failed to start again')
        checks['live'] = live_checks
else:
    checks['live'] = {'skipped': True, 'reason': 'run with --live as root'}


def run_user_live():
    import shutil
    import tempfile
    ws = Path(os.environ.get('ROBOT_BOARD_WORKSPACE', '/home/cat/work/robot-webrtc'))
    unit_dir = Path.home() / '.config' / 'systemd' / 'user'
    unit_dir.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix='t22-user-systemd-'))
    env = dict(os.environ)
    env.setdefault('XDG_RUNTIME_DIR', '/run/user/1000')
    created_units = []

    def control(*args):
        return subprocess.run(
            ['systemctl', '--user', *args], env=env,
            capture_output=True, text=True)

    def is_active(unit):
        return control('is-active', unit).stdout.strip() == 'active'

    def show_value(unit, prop):
        value = control('show', unit, '-p', prop).stdout.strip()
        if '=' in value:
            value = value.rsplit('=', 1)[1].strip()
        return value

    def main_pid(unit):
        value = show_value(unit, 'MainPID')
        try:
            return int(value)
        except ValueError:
            return 0

    def start_monotonic(unit):
        value = show_value(unit, 'ExecMainStartTimestampMonotonic')
        return int(value) if value.isdigit() else 0

    def wait_active(unit, timeout=15.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if is_active(unit):
                return True
            time.sleep(0.2)
        return False

    live_checks = {}
    try:
        bin_dir = work / 'bin'
        bin_dir.mkdir()
        wrappers = {}
        for name, use_av in (('run_data.sh', 'false'), ('run_av.sh', 'true')):
            path = bin_dir / name
            use_data = 'false' if use_av == 'true' else 'true'
            path.write_text(
                '#!/usr/bin/env bash\n'
                'set -eo pipefail\n'
                'source /opt/ros/jazzy/setup.bash\n'
                f'source {ws}/install/setup.bash\n'
                f'export LD_LIBRARY_PATH=/home/cat/local/lib:{ws}/audio-deps/usr/lib/aarch64-linux-gnu:${{LD_LIBRARY_PATH:-}}\n'
                'exec ros2 launch robot_webrtc robot_webrtc.launch.py '
                f'use_av:={use_av} use_data:={use_data} robot_id:=t22\n',
                encoding='utf-8')
            path.chmod(0o755)
            wrappers[name] = path
        gate = units_dir / 'check_ffmpeg_libx264.sh'
        for src_name, wrapper_name in (
            ('robot_webrtc_data.service', 'run_data.sh'),
            ('robot_webrtc_av.service', 'run_av.sh'),
        ):
            dst = unit_dir / src_name
            if dst.exists():
                raise RuntimeError(f'user unit already exists: {dst}')
            lines = []
            for raw in (units_dir / src_name).read_text(encoding='utf-8').splitlines():
                stripped = raw.strip()
                if stripped.startswith(('User=', 'Group=', 'SupplementaryGroups=')):
                    continue
                if stripped.startswith('WorkingDirectory='):
                    lines.append(f'WorkingDirectory={ws}')
                elif stripped.startswith('ExecStart='):
                    lines.append(f'ExecStart={wrappers[wrapper_name]}')
                elif stripped.startswith('ExecStartPre='):
                    lines.append(f'ExecStartPre={gate}')
                else:
                    lines.append(raw)
            dst.write_text('\n'.join(lines) + '\n', encoding='utf-8')
            created_units.append(dst)
        control('daemon-reload')
        control('reset-failed')
        control('start', 'robot_webrtc_data.service', 'robot_webrtc_av.service')
        data_up = wait_active('robot_webrtc_data.service')
        av_up = wait_active('robot_webrtc_av.service')
        live_checks['start_both'] = {'data': data_up, 'av': av_up}
        if not (data_up and av_up):
            status = control('status', 'robot_webrtc_data.service',
                             'robot_webrtc_av.service').stdout[-600:]
            raise RuntimeError('user systemd start failed: ' + status)
        data_pid = main_pid('robot_webrtc_data.service')
        av_pid = main_pid('robot_webrtc_av.service')
        live_checks['pids'] = {'data': data_pid, 'av': av_pid}
        live_checks['data_before_av'] = (
            start_monotonic('robot_webrtc_data.service') <=
            start_monotonic('robot_webrtc_av.service'))
        live_checks['av_after_data_property'] = (
            'robot_webrtc_data.service' in control(
                'show', 'robot_webrtc_av.service', '-p', 'After').stdout)
        if not live_checks['data_before_av']:
            raise RuntimeError('Data did not start before AV')
        control('kill', '-s', 'SIGABRT', 'robot_webrtc_av.service')
        restarted = False
        new_av_pid = av_pid
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            time.sleep(0.2)
            pid = main_pid('robot_webrtc_av.service')
            if pid > 0 and pid != av_pid and is_active('robot_webrtc_av.service'):
                new_av_pid = pid
                restarted = True
                break
        data_pid_unchanged = main_pid('robot_webrtc_data.service') == data_pid
        live_checks['av_auto_restart'] = {
            'active': restarted,
            'old_pid': av_pid,
            'new_pid': new_av_pid,
            'data_pid_unchanged': data_pid_unchanged,
        }
        if not restarted or new_av_pid == av_pid:
            raise RuntimeError('AV did not auto-restart after crash')
        if not data_pid_unchanged:
            raise RuntimeError('Data restarted when AV crashed')
        control('stop', 'robot_webrtc_av.service')
        time.sleep(1.5)
        live_checks['stop_stays_stopped'] = not is_active('robot_webrtc_av.service')
        if not live_checks['stop_stays_stopped']:
            raise RuntimeError('AV restarted after manual stop')
        control('start', 'robot_webrtc_av.service')
        live_checks['start_again'] = wait_active('robot_webrtc_av.service')
        if not live_checks['start_again']:
            raise RuntimeError('AV failed to start again')
        checks['user_live'] = live_checks
    except Exception as error:
        checks['user_live'] = live_checks
        errors.append(f'user-live: {error}')
    finally:
        control('stop', 'robot_webrtc_av.service')
        control('stop', 'robot_webrtc_data.service')
        for path in created_units:
            try:
                path.unlink()
            except OSError:
                pass
        control('daemon-reload')
        shutil.rmtree(work, ignore_errors=True)


if user_live:
    run_user_live()
elif not live:
    checks['user_live'] = {
        'skipped': True,
        'reason': 'run with --user-live (user systemd) or --live (root)',
    }

result = {
    'schema': 'ticket22-systemd-deployment-check-v1',
    'units_dir': str(units_dir),
    'checks': checks,
    'errors': errors,
    'passed': not errors,
}
text = json.dumps(result, ensure_ascii=False, indent=2)
if output:
    Path(output).parent.mkdir(parents=True, exist_ok=True)
    Path(output).write_text(text + '\n', encoding='utf-8')
print(text)
sys.exit(0 if not errors else 1)
PY
