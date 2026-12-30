#!/usr/bin/env python3
"""Ticket 23 board acceptance: package retirement, bringup/sim, NPU models.

Run on the RK3588 board after building the synced workspace:

  source /opt/ros/jazzy/setup.bash
  source /home/cat/work/robot-webrtc/install/setup.bash
  python3 tools/webrtc/ticket23/retirement_acceptance.py \
    --workspace /home/cat/work/robot-webrtc \
    --output tools/webrtc/ticket23/results/retirement_board.json
"""
import argparse
import json
import os
import re
import signal
import subprocess
import sys
import time
import traceback

EXPECTED_PACKAGES = sorted([
    'robot_webrtc', 'robot_calibration', 'robot_bringup',
    'robot_can_gateway', 'robot_description', 'robot_sim', 'robot_ydlidar',
])
FORBIDDEN_PATTERNS = ['robot_camera', 'robot_ai', 'use_ai', 'yolov8', 'keepout']


def run_command(args, timeout=60, cwd=None):
    started = time.time()
    result = subprocess.run(args, capture_output=True, text=True, timeout=timeout, cwd=cwd)
    return {
        'command': args,
        'exit_code': result.returncode,
        'stdout': result.stdout[-6000:],
        'stderr': result.stderr[-6000:],
        'duration_s': round(time.time() - started, 2),
    }


def start_launch(args, log_path):
    log_file = open(log_path, 'w', encoding='utf-8')
    process = subprocess.Popen(
        args, stdout=log_file, stderr=subprocess.STDOUT, start_new_session=True)
    return process, log_file


def stop_process(process, log_file):
    if process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait(timeout=5)
    log_file.close()


def scan_forbidden(root):
    matches = []
    for directory in ('src', 'web', 'deploy/board'):
        base = os.path.join(root, directory)
        if not os.path.isdir(base):
            continue
        for current, dirs, files in os.walk(base):
            dirs[:] = [d for d in dirs if d not in ('__pycache__', '.git', 'build', 'install', 'log')]
            for name in files:
                path = os.path.join(current, name)
                try:
                    if os.path.getsize(path) > 2 * 1024 * 1024:
                        continue
                    with open(path, 'r', encoding='utf-8', errors='ignore') as handle:
                        text = handle.read()
                except OSError:
                    continue
                lowered = text.lower()
                for pattern in FORBIDDEN_PATTERNS:
                    if pattern in lowered:
                        line = next(
                            (i + 1 for i, value in enumerate(text.splitlines())
                             if pattern in value.lower()), 0)
                        matches.append({
                            'path': os.path.relpath(path, root),
                            'pattern': pattern,
                            'line': line,
                        })
    return matches


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--workspace', default='/home/cat/work/robot-webrtc')
    parser.add_argument('--output', default='')
    parser.add_argument('--run-sim', action='store_true',
                        help='also start Gazebo headless and check no AV node appears (opt-in)')
    parser.add_argument('--sim-seconds', type=float, default=8.0)
    args = parser.parse_args()
    workspace = args.workspace
    checks = {}
    commands = []
    errors = []

    def check(name, condition, detail=''):
        checks[name] = {'ok': bool(condition), 'detail': detail}
        if not condition:
            errors.append(f'{name}: {detail}')
        return bool(condition)

    try:
        # 1) Workspace package list is exactly the 7 supported packages.
        colcon = run_command(['colcon', 'list'], cwd=workspace)
        commands.append(colcon)
        packages = []
        for line in colcon['stdout'].splitlines():
            parts = line.split()
            if parts:
                packages.append(parts[0])
        packages = sorted(set(packages))
        check('workspace_package_list', packages == EXPECTED_PACKAGES,
              json.dumps(packages, ensure_ascii=False))

        # 2) ros2 pkg list has no old packages.
        pkg_list = run_command(['ros2', 'pkg', 'list'])
        commands.append(pkg_list)
        old = [name for name in ('robot_camera', 'robot_ai')
               if name in pkg_list['stdout'].splitlines()]
        check('ros2_pkg_list_no_old_packages', not old, json.dumps(old))
        for name in EXPECTED_PACKAGES:
            check(f'pkg_prefix_{name}',
                  run_command(['ros2', 'pkg', 'prefix', name])['exit_code'] == 0,
                  name)

        # 3) bringup demo launch arguments.
        demo_args = run_command([
            'ros2', 'launch', 'robot_bringup', 'demo.launch.py', '--show-args'])
        commands.append(demo_args)
        demo_text = demo_args['stdout'] + demo_args['stderr']
        for arg in ('use_webrtc', 'use_av', 'use_data'):
            check(f'demo_arg_{arg}', arg in demo_text, arg)
        check('demo_no_use_ai', 'use_ai' not in demo_text, demo_text[-600:])

        # 4) simulation launch arguments and AV rejection.
        sim_args = run_command([
            'ros2', 'launch', 'robot_sim', 'simulation.launch.py', '--show-args'])
        commands.append(sim_args)
        sim_text = sim_args['stdout'] + sim_args['stderr']
        for arg in ('use_webrtc', 'use_av', 'use_data'):
            check(f'sim_arg_{arg}', arg in sim_text, arg)
        sim_reject = run_command([
            'ros2', 'launch', 'robot_sim', 'simulation.launch.py',
            'use_av:=true'], timeout=20)
        commands.append(sim_reject)
        reject_text = sim_reject['stdout'] + sim_reject['stderr']
        check('sim_rejects_use_av',
              sim_reject['exit_code'] != 0 and 'does not start AV' in reject_text,
              reject_text[-500:])

        # 5) Simulation launch source/args never start AV hardware.
        sim_launch = os.path.join(workspace, 'src', 'robot_sim', 'launch', 'simulation.launch.py')
        with open(sim_launch, 'r', encoding='utf-8') as handle:
            sim_source = handle.read()
        check('sim_source_use_av_false',
              "'use_av': 'false'" in sim_source and 'does not start AV' in sim_source,
              'simulation.launch.py')
        check('sim_source_no_av_hardware_include',
              "executable='robot_webrtc_av'" not in sim_source and
              "'use_av': 'false'" in sim_source, 'simulation.launch.py')
        sim_log = ''
        if args.run_sim:
            log_path = '/tmp/t23_sim_launch.log'
            process, log_file = start_launch([
                'ros2', 'launch', 'robot_sim', 'simulation.launch.py',
                'slam:=false', 'navigation:=false'], log_path)
            time.sleep(args.sim_seconds)
            nodes = run_command(['ros2', 'node', 'list'], timeout=15)
            commands.append(nodes)
            av_nodes = [line.strip() for line in nodes['stdout'].splitlines()
                        if 'robot_webrtc_av' in line or 'robot_webrtc_data' in line]
            sim_running = process.poll() is None
            stop_process(process, log_file)
            with open(log_path, 'r', encoding='utf-8', errors='ignore') as handle:
                sim_log = handle.read()[-3000:]
            check('sim_no_av_nodes', not av_nodes, json.dumps(av_nodes))
            check('sim_launch_alive_during_check', sim_running, sim_log[-1000:])

        # 6) Deployment models and RKNN 2.3.2+ runtime.
        models_dir = os.path.join(workspace, 'models')
        model_files = sorted(os.listdir(models_dir)) if os.path.isdir(models_dir) else []
        for model in ('yolo26n-seg-rk3588.rknn',
                      'yolo26n-depth-640x480-int8.rknn',
                      'yolo26n-depth-rk3588.rknn'):
            check(f'model_{model}', model in model_files, json.dumps(model_files))
        rknn_paths = ['/home/cat/.local/lib/librknnrt.so', '/usr/local/lib/librknnrt.so']
        runtime_versions = {}
        for path in rknn_paths:
            if os.path.isfile(path):
                with open(path, 'rb') as handle:
                    data = handle.read()
                versions = [m.decode('ascii', errors='ignore')
                            for m in re.findall(rb'librknnrt version: [^\x00\n\r]+', data)]
                runtime_versions[path] = versions[:1]
        check('rknn_runtime_2_3_2_user_local',
              any('2.3.2' in v for v in runtime_versions.get(
                  '/home/cat/.local/lib/librknnrt.so', [])),
              json.dumps(runtime_versions))

        # 7) Active workspace trees have no old package references.
        matches = scan_forbidden(workspace)
        check('old_references_zero_in_workspace', not matches,
              json.dumps(matches[:30], ensure_ascii=False))

        result = {
            'schema': 'ticket23-retirement-acceptance-v1',
            'workspace': workspace,
            'packages': packages,
            'checks': checks,
            'commands': commands,
            'runtime_versions': runtime_versions,
            'sim_log_tail': sim_log,
            'errors': errors,
            'passed': not errors,
        }
    except Exception as error:  # noqa: BLE001
        errors.append('exception: ' + repr(error))
        result = {
            'schema': 'ticket23-retirement-acceptance-v1',
            'workspace': workspace,
            'checks': checks,
            'commands': commands,
            'errors': errors,
            'traceback': traceback.format_exc(),
            'passed': False,
        }

    text = json.dumps(result, ensure_ascii=False, indent=2)
    if args.output:
        os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
        with open(args.output, 'w', encoding='utf-8') as handle:
            handle.write(text + '\n')
    print(text)
    return 0 if result.get('passed') else 1


if __name__ == '__main__':
    sys.exit(main())