#!/usr/bin/env python3
"""Ticket 23 VPS image tag release/rollback execution record.

Docker is not available on the board or workstation in this environment, so
this test exercises the real deploy/vps/scripts/release.sh and rollback.sh
against a temporary copy of deploy/vps with a recording docker shim.  It
verifies the exact compose invocations, tag propagation, marker rotation and
that rollback never rebuilds or deletes volumes.
"""
import argparse
import json
import os
import shutil
import stat
import subprocess
import sys
import tempfile


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', default='')
    args = parser.parse_args()
    root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
    source = os.path.join(root, 'deploy', 'vps')
    work = tempfile.mkdtemp(prefix='t23-vps-')
    checks = {}
    errors = []
    commands = []

    def check(name, condition, detail=''):
        checks[name] = {'ok': bool(condition), 'detail': detail}
        if not condition:
            errors.append(f'{name}: {detail}')
        return bool(condition)

    try:
        vps = os.path.join(work, 'vps')
        shutil.copytree(source, vps, ignore=shutil.ignore_patterns(
            '.env', '.release_current', '.release_previous', 'certs'))
        with open(os.path.join(vps, '.env'), 'w', encoding='utf-8') as handle:
            handle.write('SIGNALING_JWT_SECRET=test-only-placeholder\n')
        # Persistent volume sentinels (Docker named volumes are external; the
        # bind-mounted certs/caddy dirs must not be touched by rollback).
        for name in ('caddy_data', 'caddy_config'):
            directory = os.path.join(vps, name)
            os.makedirs(directory, exist_ok=True)
            with open(os.path.join(directory, 'sentinel'), 'w', encoding='utf-8') as handle:
                handle.write('preserve-' + name)

        bin_dir = os.path.join(work, 'bin')
        os.makedirs(bin_dir)
        docker_log = os.path.join(work, 'docker.log')
        docker_shim = os.path.join(bin_dir, 'docker')
        with open(docker_shim, 'w', encoding='utf-8') as handle:
            handle.write('#!/usr/bin/env bash\n')
            handle.write('printf "TAG=%s ARGS=%s\\n" "${ROBOT_VPS_IMAGE_TAG:-}" "$*" >> "' + docker_log + '"\n')
            handle.write('if [[ "${1:-}" == "compose" && "${2:-}" == "version" ]]; then echo "Docker Compose version v2.0-stub"; exit 0; fi\n')
            handle.write('exit 0\n')
        os.chmod(docker_shim, stat.S_IRWXU)

        env = dict(os.environ)
        env['PATH'] = bin_dir + ':' + env.get('PATH', '')

        def run(args):
            result = subprocess.run(
                args, cwd=vps, env=env, capture_output=True, text=True, timeout=30)
            commands.append({
                'command': args,
                'exit_code': result.returncode,
                'stdout': result.stdout[-3000:],
                'stderr': result.stderr[-3000:],
            })
            return result

        r1 = run(['bash', 'scripts/release.sh', 'v1', 'prod'])
        check('release_v1_exit', r1.returncode == 0, r1.stderr[-500:])
        check('release_v1_current',
              open(os.path.join(vps, '.release_current')).read().strip() == 'v1 prod',
              'release_current')
        r2 = run(['bash', 'scripts/release.sh', 'v2', 'prod'])
        check('release_v2_exit', r2.returncode == 0, r2.stderr[-500:])
        check('release_v2_current',
              open(os.path.join(vps, '.release_current')).read().strip() == 'v2 prod',
              'release_current')
        check('release_v2_previous',
              open(os.path.join(vps, '.release_previous')).read().strip() == 'v1 prod',
              'release_previous')

        # Modify persistent sentinel data between releases; rollback must keep it.
        with open(os.path.join(vps, 'caddy_data', 'sentinel'), 'w', encoding='utf-8') as handle:
            handle.write('preserve-caddy_data-after-v2')
        r3 = run(['bash', 'scripts/rollback.sh'])
        check('rollback_exit', r3.returncode == 0, r3.stderr[-500:])
        check('rollback_current',
              open(os.path.join(vps, '.release_current')).read().strip() == 'v1 prod',
              'release_current')
        check('rollback_previous',
              open(os.path.join(vps, '.release_previous')).read().strip() == 'v2 prod',
              'release_previous')
        check('rollback_keeps_persistent_data',
              open(os.path.join(vps, 'caddy_data', 'sentinel')).read() ==
              'preserve-caddy_data-after-v2' and
              open(os.path.join(vps, 'caddy_config', 'sentinel')).read() ==
              'preserve-caddy_config',
              'sentinels')

        log_text = open(docker_log, 'r', encoding='utf-8').read()
        check('build_tag_v1',
              'TAG=v1 ARGS=compose -f docker-compose.yml -f docker-compose.prod.yml build signaling' in log_text,
              log_text[-1500:])
        check('build_tag_v2',
              'TAG=v2 ARGS=compose -f docker-compose.yml -f docker-compose.prod.yml build signaling' in log_text,
              log_text[-1500:])
        check('rollback_uses_no_build_tag_v1',
              'TAG=v1 ARGS=compose -f docker-compose.yml -f docker-compose.prod.yml up -d --no-build signaling coturn caddy' in log_text,
              log_text[-1500:])
        check('rollback_preserves_prod_mode',
              'docker-compose.dev.yml' not in log_text,
              log_text[-1500:])
        check('rollback_never_down_or_removes_volumes',
              ' down ' not in log_text and 'rm ' not in log_text and ' -v' not in log_text,
              log_text[-1500:])
        compose_text = open(os.path.join(vps, 'docker-compose.yml'), 'r', encoding='utf-8').read()
        check('compose_volumes_declared',
              all(name in compose_text for name in (
                  'signaling_data', 'coturn_certs', 'caddy_data', 'caddy_config')),
              'volumes')
        result = {
            'schema': 'ticket23-vps-rollback-check-v1',
            'docker_available': False,
            'method': 'temporary deploy/vps copy + recording docker shim (no real docker in environment)',
            'checks': checks,
            'commands': commands,
            'docker_log': log_text.splitlines(),
            'errors': errors,
            'passed': not errors,
        }
    except Exception as error:  # noqa: BLE001
        errors.append(repr(error))
        result = {
            'schema': 'ticket23-vps-rollback-check-v1',
            'checks': checks,
            'commands': commands,
            'errors': errors,
            'passed': False,
        }
    finally:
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
