"""Compile the hardware-independent modules against host tests and run them.

Each test links only the sources listed for it, so a hidden call across a module boundary
shows up as a link error instead of passing silently.
"""
import argparse
import json
from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]
FOLDERS = ['User', *['User/' + d for d in ['vision', 'control', 'board', 'shared', 'integration', 'config']]]

# (label, test file, sources, needs the board/driver stubs)
TESTS = [
    ('core', 'test_core.c', ['app_math', 'vehicle_param'], False),
    ('control', 'test_control_module.c', ['speed_control', 'motion_plan', 'app_math', 'vehicle_param'], False),
    ('pursuit', 'test_pursuit_module.c', ['pursuit', 'app_math', 'vehicle_param'], False),
    ('path_ground', 'test_path_ground_module.c', ['path_ground', 'app_math', 'vehicle_param'], False),
    ('team_vision', 'test_team_vision_module.c',
     ['vision_all', 'team_vision', 'path_ground', 'pursuit', 'vehicle_param', 'app_math'], False),
    ('menu', 'test_menu.c', ['maintenance', 'menu_model', 'vehicle_param', 'app_math'], False),
    ('menu_runtime', 'test_menu_runtime.c',
     ['app_control', 'app_gyro', 'yaw_control', 'pursuit', 'motion_plan', 'speed_control', 'vehicle_param',
      'app_math'], False),
    ('menu_ui', 'test_menu_ui.c',
     ['maintenance', 'menu_model', 'menu_font', 'debug_view', 'image_tx', 'camera_frame', 'vehicle_param',
      'app_math'], True),
    ('image_tx', 'test_image_tx.c', ['image_tx', 'app_math'], False),
    ('display', 'test_display.c', ['menu_display'], True),
    ('motor_board', 'test_motor_board.c',
     ['board_motor', 'motor', 'side_encoder', 'vehicle_param', 'app_math'], True),
]


def source(name):
    return str(next((ROOT / 'User').rglob(name + '.c')))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cc', default=shutil.which('gcc') or 'gcc')
    parser.add_argument('--only', help='run one test by label')
    args = parser.parse_args()
    out = ROOT / 'build/host'
    out.mkdir(parents=True, exist_ok=True)
    includes = [arg for folder in FOLDERS for arg in ['-I', str(ROOT / folder)]]
    results = []
    for label, test, sources, stubs in TESTS:
        if args.only and args.only != label:
            continue
        exe = out / ('test_' + label + '.exe')
        cmd = [args.cc, '-std=c11', '-Wall', '-Wextra', '-Werror', '-O2', *includes,
               *(['-I', str(ROOT / 'tests/stubs')] if stubs else []),
               str(ROOT / 'tests' / test), *[source(n) for n in sources], '-lm', '-o', str(exe)]
        subprocess.run(cmd, check=True)
        result = subprocess.run([str(exe)], capture_output=True, text=True, check=True)
        results.append({'profile': label, 'result': result.stdout.strip()})
        print(result.stdout.strip())
    (out / 'test-report.json').write_text(json.dumps({
        'compiler': subprocess.check_output([args.cc, '--version'], text=True).splitlines()[0],
        'results': results, 'status': 'PASS'
    }, indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()
