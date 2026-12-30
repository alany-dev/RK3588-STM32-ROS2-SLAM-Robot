#!/usr/bin/env python3
"""Ticket 23 board acceptance: versioned install, user systemd and rollback.

Runs as the board user (no root) with systemd --user.  Verifies:
  - install_release.sh creates releases/<version>, current/previous symlinks,
    bin/deploy/models/release.json and persistent data dirs;
  - systemd --user start / status / restart AV only (Data PID unchanged) /
    stop / start;
  - install v2 switches current/previous and restarts services;
  - rollback_release.sh --previous switches back and restarts services;
  - calibration/maps/config persistent data survives install and rollback.
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time


def run(args, env=None, timeout=120):
    started = time.time()
    result = subprocess.run(args, env=env, capture_output=True, text=True, timeout=timeout)
    return {
        'command': args,
        'exit_code': result.returncode,
        'stdout': result.stdout[-4000:],
        'stderr': result.stderr[-4000:],
        'duration_s': round(time.time() - started, 2),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--workspace', default='/home/cat/work/robot-webrtc')
    parser.add_argument('--output', default='')
    args = parser.parse_args()
    workspace = args.workspace
    board_dir = os.path.join(workspace, 'deploy', 'board')
    install_script = os.path.join(board_dir, 'install_release.sh')
    rollback_script = os.path.join(board_dir, 'rollback_release.sh')
    work = tempfile.mkdtemp(prefix='t23-deploy-')
    root = os.path.join(work, 'root')
    data_dir = os.path.join(work, 'data')
    home = os.path.expanduser('~')
    user_unit_dir = os.path.join(home, '.config', 'systemd', 'user')
    env_dir = os.path.join(home, '.config', 'robot_webrtc')
    env_file = os.path.join(env_dir, 'robot_webrtc.env')
    unit_names = ['robot_webrtc_data.service', 'robot_webrtc_av.service']
    unit_paths = [os.path.join(user_unit_dir, name) for name in unit_names]
    backups = []
    env_existed = os.path.exists(env_file)
    checks = {}
    commands = []
    errors = []
    env = dict(os.environ)
    env.setdefault('XDG_RUNTIME_DIR', '/run/user/%d' % os.getuid())

    def check(name, condition, detail=''):
        checks[name] = {'ok': bool(condition), 'detail': detail}
        if not condition:
            errors.append(f'{name}: {detail}')
        return bool(condition)

    def systemctl(*extra, timeout=60):
        return run(['systemctl', '--user', *extra], env=env, timeout=timeout)

    def is_active(unit):
        return systemctl('is-active', unit, timeout=15)['stdout'].strip() == 'active'

    def show(unit, prop):
        result = systemctl('show', unit, '-p', prop, timeout=15)
        value = result['stdout'].strip()
        if '=' in value:
            value = value.rsplit('=', 1)[1].strip()
        return value

    def main_pid(unit):
        try:
            return int(show(unit, 'MainPID'))
        except ValueError:
            return 0

    def wait_active(unit, timeout=30.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            if is_active(unit):
                return True
            time.sleep(0.3)
        return False

    def wait_inactive(unit, timeout=15.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            if not is_active(unit):
                return True
            time.sleep(0.3)
        return False

    try:
        # Back up any pre-existing user units/env so cleanup restores state.
        for path in unit_paths + [env_file]:
            if os.path.exists(path):
                backup = path + '.t23-backup'
                shutil.copy2(path, backup)
                backups.append((path, backup))

        for directory in (os.path.join(data_dir, 'calibration'),
                          os.path.join(data_dir, 'maps'),
                          os.path.join(data_dir, 'config')):
            os.makedirs(directory, exist_ok=True)
        persistent = {
            'calibration': os.path.join(data_dir, 'calibration', 'calibration.yaml'),
            'maps': os.path.join(data_dir, 'maps', 'map.yaml'),
            'config': os.path.join(data_dir, 'config', 'deployment.yaml'),
        }
        contents = {
            'calibration': 'persist-calibration-v1\n',
            'maps': 'persist-map-v1\n',
            'config': 'persist-config-v1\n',
        }
        for key, path in persistent.items():
            with open(path, 'w', encoding='utf-8') as handle:
                handle.write(contents[key])

        def data_intact():
            for key, path in persistent.items():
                if not os.path.isfile(path):
                    return False
                if open(path, 'r', encoding='utf-8').read() != contents[key]:
                    return False
            return True

        # 1) Install v1 (files/symlink/units, no restart yet).
        r = run(['bash', install_script, '--user', '--version', 'v1',
                 '--root', root, '--data-dir', data_dir,
                 '--source-workspace', workspace, '--no-restart'], env=env)
        commands.append(r)
        check('install_v1_exit', r['exit_code'] == 0, r['stderr'][-800:] + r['stdout'][-800:])
        check('install_v1_current',
              os.path.realpath(os.path.join(root, 'current')) ==
              os.path.realpath(os.path.join(root, 'releases', 'v1')),
              os.path.realpath(os.path.join(root, 'current')))
        release_v1 = os.path.join(root, 'releases', 'v1')
        for item in ('install/setup.bash', 'bin/run_av.sh', 'bin/run_data.sh',
                     'bin/check_ffmpeg_libx264.sh', 'deploy/board/README.md',
                     'models/yolo26n-seg-rk3588.rknn', 'release.json'):
            check(f'install_v1_contains_{item}',
                  os.path.exists(os.path.join(release_v1, item)),
                  os.path.join(release_v1, item))
        check('install_v1_units_installed',
              all(os.path.isfile(path) for path in unit_paths),
              json.dumps(unit_paths))
        check('install_v1_data_dirs_created',
              all(os.path.isdir(os.path.join(data_dir, name))
                  for name in ('calibration', 'maps', 'config')),
              data_dir)
        check('install_v1_persistent_data_intact', data_intact(), 'data')

        # 2) Start both user services; Data before AV; AV restart keeps Data PID.
        systemctl('daemon-reload')
        systemctl('reset-failed')
        start = systemctl('start', *unit_names)
        commands.append(start)
        data_up = wait_active('robot_webrtc_data.service')
        av_up = wait_active('robot_webrtc_av.service')
        check('systemd_start_both', start['exit_code'] == 0 and data_up and av_up,
              json.dumps({'exit': start['exit_code'], 'data': data_up, 'av': av_up,
                          'stderr': start['stderr'][-600:]}))
        data_pid = main_pid('robot_webrtc_data.service')
        av_pid = main_pid('robot_webrtc_av.service')
        check('systemd_pids', data_pid > 0 and av_pid > 0,
              json.dumps({'data': data_pid, 'av': av_pid}))
        try:
            data_start = int(show('robot_webrtc_data.service', 'ExecMainStartTimestampMonotonic'))
            av_start = int(show('robot_webrtc_av.service', 'ExecMainStartTimestampMonotonic'))
        except ValueError:
            data_start = av_start = 0
        check('systemd_data_before_av', data_start > 0 and av_start > 0 and data_start <= av_start,
              json.dumps({'data_start': data_start, 'av_start': av_start}))

        restart_av = systemctl('restart', 'robot_webrtc_av.service')
        commands.append(restart_av)
        deadline = time.time() + 25.0
        new_av_pid = av_pid
        while time.time() < deadline:
            candidate = main_pid('robot_webrtc_av.service')
            if candidate > 0 and candidate != av_pid and is_active('robot_webrtc_av.service'):
                new_av_pid = candidate
                break
            time.sleep(0.3)
        check('systemd_restart_av_only',
              restart_av['exit_code'] == 0 and new_av_pid != av_pid and
              main_pid('robot_webrtc_data.service') == data_pid,
              json.dumps({'old_av': av_pid, 'new_av': new_av_pid,
                          'data_pid': main_pid('robot_webrtc_data.service')}))
        stop_av = systemctl('stop', 'robot_webrtc_av.service')
        commands.append(stop_av)
        stopped = wait_inactive('robot_webrtc_av.service')
        start_av = systemctl('start', 'robot_webrtc_av.service')
        commands.append(start_av)
        restarted = wait_active('robot_webrtc_av.service')
        check('systemd_stop_start_av', stop_av['exit_code'] == 0 and stopped and
              start_av['exit_code'] == 0 and restarted,
              json.dumps({'stopped': stopped, 'restarted': restarted}))

        # 3) Install v2 (with restart); current/previous rotate.
        r = run(['bash', install_script, '--user', '--version', 'v2',
                 '--root', root, '--data-dir', data_dir,
                 '--source-workspace', workspace], env=env, timeout=180)
        commands.append(r)
        check('install_v2_exit', r['exit_code'] == 0, r['stderr'][-800:] + r['stdout'][-800:])
        check('install_v2_current',
              os.path.realpath(os.path.join(root, 'current')) ==
              os.path.realpath(os.path.join(root, 'releases', 'v2')),
              os.path.realpath(os.path.join(root, 'current')))
        check('install_v2_previous',
              os.path.realpath(os.path.join(root, 'previous')) ==
              os.path.realpath(os.path.join(root, 'releases', 'v1')),
              os.path.realpath(os.path.join(root, 'previous')))
        check('install_v2_services_active',
              wait_active('robot_webrtc_data.service') and
              wait_active('robot_webrtc_av.service'), 'services')
        check('install_v2_persistent_data_intact', data_intact(), 'data')

        # 4) Rollback to previous (v1) with restart; persistent data untouched.
        r = run(['bash', rollback_script, '--user', '--previous',
                 '--root', root, '--data-dir', data_dir], env=env, timeout=120)
        commands.append(r)
        check('rollback_exit', r['exit_code'] == 0, r['stderr'][-800:] + r['stdout'][-800:])
        check('rollback_current_v1',
              os.path.realpath(os.path.join(root, 'current')) ==
              os.path.realpath(os.path.join(root, 'releases', 'v1')),
              os.path.realpath(os.path.join(root, 'current')))
        check('rollback_previous_v2',
              os.path.realpath(os.path.join(root, 'previous')) ==
              os.path.realpath(os.path.join(root, 'releases', 'v2')),
              os.path.realpath(os.path.join(root, 'previous')))
        check('rollback_both_releases_kept',
              os.path.isdir(os.path.join(root, 'releases', 'v1')) and
              os.path.isdir(os.path.join(root, 'releases', 'v2')), 'releases')
        check('rollback_services_active',
              wait_active('robot_webrtc_data.service') and
              wait_active('robot_webrtc_av.service'), 'services')
        check('rollback_persistent_data_intact', data_intact(), 'data')
        listing = run(['bash', rollback_script, '--user', '--list', '--root', root], env=env)
        commands.append(listing)
        check('rollback_list',
              listing['exit_code'] == 0 and 'v1' in listing['stdout'] and
              'v2' in listing['stdout'], listing['stdout'][-500:])

        result = {
            'schema': 'ticket23-deployment-rollback-acceptance-v1',
            'method': 'systemd --user with isolated temp root/data dirs (no root on board)',
            'root': root,
            'data_dir': data_dir,
            'checks': checks,
            'commands': commands,
            'errors': errors,
            'passed': not errors,
        }
    except Exception as error:  # noqa: BLE001
        errors.append(repr(error))
        result = {
            'schema': 'ticket23-deployment-rollback-acceptance-v1',
            'checks': checks,
            'commands': commands,
            'errors': errors,
            'passed': False,
        }
    finally:
        # Stop and clean up user units / env file we installed.
        try:
            systemctl('stop', *unit_names, timeout=30)
            for path in unit_paths:
                if os.path.exists(path):
                    os.unlink(path)
            for path, backup in backups:
                if os.path.exists(backup):
                    shutil.move(backup, path)
            if not env_existed and env_file and os.path.exists(env_file):
                os.unlink(env_file)
            if os.path.isdir(env_dir) and not os.listdir(env_dir):
                os.rmdir(env_dir)
            systemctl('daemon-reload')
            systemctl('reset-failed')
        except Exception:
            pass
        shutil.rmtree(work, ignore_errors=True)

    text = json.dumps(result, ensure_ascii=False, indent=2)
    if args.output:
        os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
        with open(args.output, 'w', encoding='utf-8') as handle:
            handle.write(text + '\n')
    print(text)
    return 0 if result.get('passed') else 1


if __name__ == '__main__':
    sys.exit(main())