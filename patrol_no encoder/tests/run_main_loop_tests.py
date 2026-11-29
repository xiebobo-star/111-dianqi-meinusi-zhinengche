"""Build and run the CPU0 main-loop host regressions (no ADS / no board needed).

Two suites are compiled against the real application sources with host stubs:

  main_loop_suite.c.txt  no-frame and delayed-frame/timeout/resume scenarios (arguments 0 / 1)
  serial_img_suite.c.txt long-press key4 -> UART grayscale-image mode (arguments mode / stuck)

Usage:
    python tests/run_main_loop_tests.py --output <dir outside the ADS project> [--cc <wrapper>]

`--cc` accepts a wrapper .bat, e.g. one that runs `<python> -m ziglang cc %*`; on Windows that is the
usual way to get a C compiler. Keep every generated executable outside the ADS project.
"""
import argparse
import pathlib
import subprocess
import sys

p = argparse.ArgumentParser()
p.add_argument('--output', required=True)
p.add_argument('--cc', default='gcc')
a = p.parse_args()
root = pathlib.Path(__file__).resolve().parents[1]
out = pathlib.Path(a.output).resolve()
if root == out or root in out.parents:
    raise SystemExit('Use an output directory outside the ADS project.')
out.mkdir(parents=True, exist_ok=True)

# -UNDEBUG matters: zig cc -O2 defines NDEBUG, which would silently compile every assert() out.
flags = [a.cc, '-std=c99', '-O2', '-UNDEBUG', '-Wall', '-Wextra', '-Werror',
         '-Wno-unknown-pragmas',
         '-DHOST_BOARD_STUB', '-DHOST_MAIN_STUB',
         '-I' + str(root / 'tests'), '-I' + str(root / 'user')]
sources = [str(root / 'user' / name) for name in
           ('car_image.c', 'car_pid.c', 'car_ring.c', 'car_turn.c',
            'car_control.c', 'car_finish.c', 'car_board.c', 'car_skeleton.c')]


def build(suite, exe):
    subprocess.run(flags + sources + ['-x', 'c', str(root / 'tests' / suite), '-o', str(exe)],
                   check=True)
    return exe


def run(exe, *args):
    subprocess.run([str(exe)] + list(args), check=True)


main_loop = build('main_loop_suite.c.txt', out / 'main_loop_tests.exe')
run(main_loop, '0')                     # no frames: heartbeat + start gate
run(main_loop, '1')                     # delayed first frame / image-timeout stop / resume

serial_img = build('serial_img_suite.c.txt', out / 'serial_img_tests.exe')
run(serial_img, 'mode')                 # long-press enter -> send raw frames -> long-press exit
run(serial_img, 'stuck')                # key held from power-on must be ignored

print('main loop + serial image suites: all PASS')
