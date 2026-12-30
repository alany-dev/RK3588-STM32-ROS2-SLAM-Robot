#!/usr/bin/env python3
"""Ticket 23 local static retirement / secret / deployment checks."""
import argparse
import json
import os
import re
import subprocess
import sys

EXPECTED_PACKAGES = sorted([
    'robot_webrtc', 'robot_calibration', 'robot_bringup',
    'robot_can_gateway', 'robot_description', 'robot_sim', 'robot_ydlidar',
])
OLD_PACKAGES = ['robot_camera', 'robot_ai']
FORBIDDEN = ['robot_camera', 'robot_ai', 'use_ai', 'yolov8', 'keepout']
ACTIVE_PATHS = [
    'README.md',
    'app/src',
    'web',
    'deploy',
    'docs/hardware',
    'docs/development',
    'tools/README.md',
    'tools/npu/README.md',
    'tools/webrtc/media/README.md',
]
EXCLUDE_PREFIXES = [
    'tools/webrtc/ticket23/retirement_acceptance.py',
    'tools/webrtc/ticket23/retirement_static_check.py',
]


def repo_root():
    return os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))


def iter_files(root, path):
    full = os.path.join(root, path)
    if os.path.isfile(full):
        yield full
        return
    for current, dirs, files in os.walk(full):
        dirs[:] = [d for d in dirs if d not in ('__pycache__', '.pytest_cache', '.git')]
        for name in files:
            yield os.path.join(current, name)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', default='')
    args = parser.parse_args()
    root = repo_root()
    checks = {}
    errors = []

    def check(name, condition, detail=''):
        checks[name] = {'ok': bool(condition), 'detail': detail}
        if not condition:
            errors.append(f'{name}: {detail}')
        return bool(condition)

    # 1) Package list and old package directories.
    package_dirs = sorted(
        name for name in os.listdir(os.path.join(root, 'app', 'src'))
        if os.path.isfile(os.path.join(root, 'app', 'src', name, 'package.xml')))
    check('package_dirs_exact', package_dirs == EXPECTED_PACKAGES,
          json.dumps(package_dirs))
    old_dirs = [name for name in OLD_PACKAGES
                if os.path.exists(os.path.join(root, 'app', 'src', name))]
    check('old_package_dirs_absent', not old_dirs, json.dumps(old_dirs))

    # 2) Old references in active source/docs/deploy.
    matches = []
    for path in ACTIVE_PATHS:
        full = os.path.join(root, path)
        if not os.path.exists(full):
            matches.append({'path': path, 'pattern': '<missing>', 'line': 0})
            continue
        for file_path in iter_files(root, path):
            rel = os.path.relpath(file_path, root)
            if rel in EXCLUDE_PREFIXES:
                continue
            try:
                if os.path.getsize(file_path) > 2 * 1024 * 1024:
                    continue
                with open(file_path, 'r', encoding='utf-8', errors='ignore') as handle:
                    text = handle.read()
            except OSError:
                continue
            lowered = text.lower()
            for pattern in FORBIDDEN:
                if pattern in lowered:
                    line = next((i + 1 for i, value in enumerate(text.splitlines())
                                 if pattern in value.lower()), 0)
                    matches.append({'path': rel, 'pattern': pattern, 'line': line})
    check('old_references_zero_active', not matches,
          json.dumps(matches[:40], ensure_ascii=False))

    # 3) tools/npu cleanup + YOLO26 models present.
    old_npu = []
    for name in ('bench_cpu.py', 'check0_base_optimize.onnx',
                 'check2_correct_ops.onnx', 'check3_fuse_ops.onnx',
                 'convert_yolov8_to_rknn.py', 'yolov8n.onnx', 'yolov8n.pt',
                 'yolov8n_fp16.rknn', 'yolov8n_fp16_rk3588.rknn',
                 'yolov8n_rknn_model_zoo.onnx'):
        if os.path.exists(os.path.join(root, 'tools', 'npu', name)):
            old_npu.append(name)
    check('old_npu_assets_absent', not old_npu, json.dumps(old_npu))
    models_dir = os.path.join(root, 'tools', 'npu', 'yolo26', 'models')
    models = sorted(os.listdir(models_dir)) if os.path.isdir(models_dir) else []
    for model in ('yolo26n-seg-rk3588.rknn',
                  'yolo26n-depth-640x480-int8.rknn',
                  'yolo26n-depth-rk3588.rknn'):
        check(f'npu_model_{model}', model in models, json.dumps(models))
    try:
        with open(os.path.join(models_dir, 'export_manifest.json'), 'r', encoding='utf-8') as handle:
            json.load(handle)
        check('npu_export_manifest_json', True, 'valid')
    except Exception as error:  # noqa: BLE001
        check('npu_export_manifest_json', False, repr(error))

    # 4) bringup / simulation launch contract.
    demo_launch = os.path.join(root, 'app', 'src', 'robot_bringup', 'launch', 'demo.launch.py')
    with open(demo_launch, 'r', encoding='utf-8') as handle:
        demo_text = handle.read()
    for arg in ('use_webrtc', 'use_av', 'use_data'):
        check(f'bringup_arg_{arg}', f"'{arg}'" in demo_text, arg)
    check('bringup_no_use_ai', 'use_ai' not in demo_text, 'use_ai')
    sim_launch = os.path.join(root, 'app', 'src', 'robot_sim', 'launch', 'simulation.launch.py')
    with open(sim_launch, 'r', encoding='utf-8') as handle:
        sim_text = handle.read()
    check('sim_use_av_false', "'use_av': 'false'" in sim_text, 'use_av false')
    check('sim_rejects_use_av', 'does not start AV' in sim_text, 'reject message')

    # 5) robot_calibration + AV calibration mode wiring.
    calib_readme = os.path.join(root, 'app', 'src', 'robot_calibration', 'README.md')
    check('robot_calibration_readme', os.path.isfile(calib_readme), calib_readme)
    check('calibration_launch_file', os.path.isfile(os.path.join(
        root, 'app', 'src', 'robot_webrtc', 'launch', 'calibration.launch.py')),
        'calibration.launch.py')
    av_node = os.path.join(root, 'app', 'src', 'robot_webrtc', 'src', 'av', 'node', 'av_node.cpp')
    with open(av_node, 'r', encoding='utf-8') as handle:
        av_text = handle.read()
    for token in ('calibration_mode', 'calibration_file', '/robot_webrtc/av/imu_debug',
                  'device_lock_file', 'calibration.version'):
        check(f'av_calibration_token_{token}', token in av_text, token)

    # 6) deployment scripts and persistent data contract.
    board = os.path.join(root, 'deploy', 'board')
    for name in ('install_release.sh', 'rollback_release.sh', 'run_av.sh', 'run_data.sh'):
        path = os.path.join(board, name)
        syntax = False
        if os.path.isfile(path):
            syntax = subprocess.run(['bash', '-n', path]).returncode == 0
        check(f'board_script_{name}',
              os.path.isfile(path) and os.access(path, os.X_OK) and syntax,
              f'exists={os.path.isfile(path)} executable={os.access(path, os.X_OK)} syntax={syntax}')
    with open(os.path.join(board, 'install_release.sh'), 'r', encoding='utf-8') as handle:
        install_text = handle.read()
    with open(os.path.join(board, 'rollback_release.sh'), 'r', encoding='utf-8') as handle:
        rollback_text = handle.read()
    check('install_versioned_layout',
          'releases/' in install_text and 'current' in install_text and
          'calibration' in install_text and 'maps' in install_text,
          'versioned + data dirs')
    check('rollback_never_deletes_data',
          'rm -rf' not in rollback_text and 'calibration' not in rollback_text.replace(
              'Persistent data (calibration/maps/config) is never touched.', ''),
          'rollback script does not delete data')
    vps = os.path.join(root, 'deploy', 'vps')
    for name in ('scripts/release.sh', 'scripts/rollback.sh'):
        path = os.path.join(vps, name)
        syntax = subprocess.run(['bash', '-n', path]).returncode == 0 if os.path.isfile(path) else False
        check(f'vps_script_{name}', os.path.isfile(path) and syntax, f'syntax={syntax}')
    with open(os.path.join(vps, 'docker-compose.yml'), 'r', encoding='utf-8') as handle:
        compose_text = handle.read()
    check('vps_image_tag_variable',
          'ROBOT_VPS_IMAGE_TAG' in compose_text and
          'COTURN_IMAGE' not in compose_text and 'CADDY_IMAGE' not in compose_text,
          'compose image tag')
    with open(os.path.join(vps, 'scripts', 'rollback.sh'), 'r', encoding='utf-8') as handle:
        vps_rollback = handle.read()
    check('vps_rollback_no_volume_delete',
          'down -v' not in vps_rollback and '--no-build' in vps_rollback,
          'rollback up -d --no-build')

    # 7) No hardcoded secrets in tracked config/deploy.
    secret_hits = []
    secret_patterns = [
        re.compile(r'-----BEGIN [A-Z ]*PRIVATE KEY-----'),
        re.compile(r'OPENSSH PRIVATE KEY'),
    ]
    secret_value_patterns = [
        (re.compile(r'^\s*(?:signaling_secret|jwt_secret):\s*["\']?(.+?)["\']?\s*$'), 'robot_webrtc.yaml'),
    ]
    for base in ('deploy', 'app/src/robot_webrtc/config', 'app/src/robot_webrtc/launch'):
        for file_path in iter_files(root, base):
            rel = os.path.relpath(file_path, root)
            if rel.endswith('.example') or rel.endswith('.md'):
                continue
            try:
                with open(file_path, 'r', encoding='utf-8', errors='ignore') as handle:
                    text = handle.read()
            except OSError:
                continue
            for pattern in secret_patterns:
                if pattern.search(text):
                    secret_hits.append({'path': rel, 'pattern': pattern.pattern})
            if rel.endswith('robot_webrtc.yaml'):
                for line in text.splitlines():
                    match = re.match(r'^\s*(signaling_secret|jwt_secret):\s*(.*)$', line)
                    if match and match.group(2).strip().strip('"\'') != '':
                        secret_hits.append({'path': rel, 'line': line.strip()})
    env_example = os.path.join(vps, '.env.example')
    with open(env_example, 'r', encoding='utf-8') as handle:
        env_text = handle.read()
    check('vps_env_example_placeholders_only',
          'REPLACE_WITH' in env_text and 'SIGNALING_JWT_SECRET=REPLACE_WITH' in env_text,
          'placeholders')
    check('no_hardcoded_secrets', not secret_hits, json.dumps(secret_hits))

    result = {
        'schema': 'ticket23-retirement-static-check-v1',
        'repo_root': root,
        'packages': package_dirs,
        'checks': checks,
        'errors': errors,
        'passed': not errors,
    }
    text = json.dumps(result, ensure_ascii=False, indent=2)
    if args.output:
        os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
        with open(args.output, 'w', encoding='utf-8') as handle:
            handle.write(text + '\n')
    print(text)
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
