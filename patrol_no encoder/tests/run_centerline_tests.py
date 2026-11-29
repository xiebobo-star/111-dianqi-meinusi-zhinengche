"""Run current centerline/control/board tests; output must be outside ADS project."""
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
    parser.error(f'Compiler not found: {args.cc}')
env = dict(os.environ)
env['PATH'] = str(Path(compiler).parent) + os.pathsep + env.get('PATH', '')
common = [compiler, '-std=c99', '-O2', '-UNDEBUG', '-Wall', '-Wextra', '-Werror',
          '-Wno-unknown-pragmas', '-I'+str(root/'tests'), '-I'+str(root/'user')]
sources = [str(root/'user'/name) for name in
           ('car_image.c', 'car_pid.c', 'car_ring.c', 'car_turn.c', 'car_control.c', 'car_finish.c',
            'car_skeleton.c')]
for suite, flags, extra in [
    ('centerline', [], []),
    ('entry_follow', [], []),
    ('skeleton', [], []),
    ('vision_only', [], []),
    ('board', ['-DHOST_BOARD_STUB', '-DCAR_DRIVE_ENABLE=0'], ['car_board.c']),
    ('board', ['-DHOST_BOARD_STUB', '-DCAR_DRIVE_ENABLE=1'], ['car_board.c']),
]:
    exe = out / (suite + ('_drive'+flags[-1][-1] if flags else '') + '.exe')
    subprocess.run(common + flags + sources + [str(root/'user'/n) for n in extra] +
                   ['-x', 'c', str(root/'tests'/f'{suite}_suite.c.txt'), '-o', str(exe)],
                   env=env, check=True, timeout=60)
    subprocess.run([str(exe)], env=env, check=True, timeout=15)

main_exe = out / 'main_loop.exe'
subprocess.run(common + ['-DHOST_BOARD_STUB', '-DHOST_MAIN_STUB'] + sources +
               [str(root/'user/car_board.c'), '-x', 'c',
                str(root/'tests/main_loop_suite.c.txt'), '-o', str(main_exe)],
               env=env, check=True, timeout=60)
for scenario in ('0', '1'):
    subprocess.run([str(main_exe), scenario], env=env, check=True, timeout=15)
