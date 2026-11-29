"""Check the supplied finish detector and real board/main dispatch with working-tree settings."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--output', required=True)
p.add_argument('--cc', default='gcc')
a = p.parse_args()
root = Path(__file__).resolve().parents[1]
out = Path(a.output).resolve()
if root == out or root in out.parents:
    p.error('Use an output directory outside the ADS project.')
out.mkdir(parents=True, exist_ok=True)
cc = shutil.which(a.cc)
if not cc:
    p.error('C compiler not found')
env = dict(os.environ)
env['PATH'] = str(Path(cc).parent) + os.pathsep + env.get('PATH', '')
common = [cc, '-std=c99', '-O2', '-UNDEBUG', '-Wall', '-Wextra', '-Werror',
          '-Wno-unknown-pragmas', '-Wno-type-limits', '-DHOST_BOARD_STUB',
          '-DHOST_MAIN_STUB', '-DCAR_IMU_ENABLE=0',
          '-I'+str(root/'tests'), '-I'+str(root/'user')]
modules = ['car_image', 'car_control', 'car_pid', 'car_turn', 'car_ring',
           'car_skeleton', 'car_finish']
for name, flags in [('contrast', [])]:
    exe = out/(name+'.exe')
    subprocess.run(common+flags+[str(root/'user/car_finish.c'), '-x', 'c',
                   str(root/'tests/finish_contrast_suite.c.txt'), '-o', str(exe)],
                   env=env, check=True, timeout=60)
    subprocess.run([str(exe)], env=env, check=True, timeout=30)
for name, flags in [('default', []), ('decimation', ['-DCAM_DECIMATE_N=4'])]:
    exe = out/(name+'.exe')
    subprocess.run(common+flags+[str(root/'user'/(n+'.c')) for n in modules]+
                   ['-x', 'c', str(root/'tests/finish_priority_suite.c.txt'), '-o', str(exe)],
                   env=env, check=True, timeout=60)
    subprocess.run([str(exe)], env=env, check=True, timeout=30)
    if name == 'decimation':
        # Running the real core0 loop proves the fresh-frame skip gate cannot hide the check.
        loop = out/'decimation_loop.exe'
        subprocess.run(common+flags+['-DCAR_FRAME_TIMEOUT_STOP=1']+
                       [str(root/'user'/(n+'.c')) for n in modules+['car_board']]+
                       ['-x', 'c', str(root/'tests/main_loop_suite.c.txt'), '-o', str(loop)],
                       env=env, check=True, timeout=60)
        subprocess.run([str(loop), '1'], env=env, check=True, timeout=30)
# Both diagnostic-only and disabled configurations must still compile.
for name, flags in [('dry', ['-DCAR_FINISH_DRY_RUN=1']), ('disabled', ['-DCAR_FINISH_ENABLE=0'])]:
    subprocess.run(common+flags+['-c', str(root/'user/cpu0_main.c'), '-o', str(out/(name+'.o'))],
                   env=env, check=True, timeout=60)
    subprocess.run(common+flags+['-c', str(root/'user/car_finish.c'), '-o', str(out/(name+'_module.o'))],
                   env=env, check=True, timeout=60)
print('PASS: working-tree black-stop priority and configuration compilation')
