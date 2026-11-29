"""Run strict white-road continuity and current control regressions outside ADS."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output', required=True)
parser.add_argument('--cc', default='gcc')
args = parser.parse_args()
root = Path(__file__).resolve().parents[1]
out = Path(args.output).resolve()
if out == root or root in out.parents:
    parser.error('Use an output directory outside the ADS project.')
out.mkdir(parents=True, exist_ok=True)
compiler = shutil.which(args.cc)
if not compiler:
    parser.error('C compiler not found')
env = dict(os.environ)
env['PATH'] = str(Path(compiler).parent) + os.pathsep + env.get('PATH', '')
common = [compiler, '-std=c99', '-O2', '-UNDEBUG', '-Wall', '-Wextra', '-Werror',
          '-Wno-unknown-pragmas', '-Wno-type-limits',
          '-I'+str(root/'tests'), '-I'+str(root/'user')]
priority_exe = out/'road_priority.exe'
subprocess.run(common + ['-x', 'c', str(root/'tests/road_priority_suite.c.txt'),
                        '-o', str(priority_exe)], env=env, check=True, timeout=60)
subprocess.run([str(priority_exe)], env=env, check=True, timeout=30)
modules = ['car_image.c', 'car_pid.c', 'car_ring.c', 'car_turn.c',
           'car_control.c', 'car_finish.c', 'car_skeleton.c']

def build_run(suite, flags=(), extra=(), scenarios=((),)):
    exe = out / (suite + ('_drive0' if '-DCAR_DRIVE_ENABLE=0' in flags else '') + '.exe')
    subprocess.run(common + list(flags) + [str(root/'user'/n) for n in modules+list(extra)] +
                   ['-x', 'c', str(root/'tests'/f'{suite}_suite.c.txt'), '-o', str(exe)],
                   env=env, check=True, timeout=60)
    for scenario in scenarios:
        subprocess.run([str(exe), *scenario], env=env, check=True, timeout=30)

for suite in ('road_connected', 'centerline', 'entry_follow', 'exit_straight', 'vision_only'):
    build_run(suite)
# Existing hardware stubs omit IMU; old timeout assertions require explicit timeout stop.
board_flags = ['-DHOST_BOARD_STUB', '-DCAR_IMU_ENABLE=0', '-DCAR_FRAME_TIMEOUT_STOP=1']
for drive in (0, 1):
    build_run('board', board_flags+[f'-DCAR_DRIVE_ENABLE={drive}'], ['car_board.c'])
build_run('main_loop', board_flags+['-DHOST_MAIN_STUB'], ['car_board.c'], [('0',), ('1',)])
build_run('finish_priority', ['-DHOST_BOARD_STUB', '-DHOST_MAIN_STUB', '-DCAR_IMU_ENABLE=0'])
subprocess.run(common + ['-DCAR_IMG_ROAD_CONNECTED=0', '-c', str(root/'user/car_image.c'),
                        '-o', str(out/'image_rollback.o')], env=env, check=True, timeout=60)
print('PASS: connected-road, controls, board, main loop and rollback compilation')
