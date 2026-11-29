"""Replay ABC entrance photos, supplemental BC/C geometry and continuous ring-side paths.

Outputs must stay outside the ADS project. Requires a C99 host compiler.
"""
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
cc = shutil.which(args.cc)
if not cc:
    parser.error('C compiler not found')
env = dict(os.environ)
env['PATH'] = str(Path(cc).parent) + os.pathsep + env.get('PATH', '')
common = [cc, '-std=c99', '-O2', '-UNDEBUG', '-Wall', '-Wextra', '-Werror',
          '-Wno-unknown-pragmas', '-I'+str(root/'tests'), '-I'+str(root/'user')]
exe = out/'abc_ring.exe'
subprocess.run(common + ['-x', 'c', str(root/'tests/abc_ring_suite.c.txt'),
                        '-o', str(exe)], env=env, check=True)

def run(*argv):
    subprocess.run([str(exe), *map(str, argv)], env=env, check=True,
                   stdout=subprocess.PIPE, timeout=15)

run()
entrance = root/'recordings/实拍视觉参考/圆环-第二个弯（岔口上）/gray.bin'
positive = sorted((root/'tests/data/ring_abc').glob('*.gray'))
assert len(positive) == 8, 'Expected both four-frame reference captures'
for p in positive:
    run(p, 7, entrance)
negative_count = 0
for recording in sorted((root/'recordings').rglob('gray.bin')):
    if not any(word in str(recording) for word in ('十字', '出圆环', '第二个弯')):
        continue
    data = recording.read_bytes()
    assert len(data) % 22560 == 0
    for offset in range(0, len(data), 22560):
        p = out/'negative.gray'
        p.write_bytes(data[offset:offset+22560])
        run(p, 0)
        negative_count += 1
print(f'PASS: ABC/BC geometry and ring paths, {len(positive)} photo/entry sequences, '
      f'{negative_count} negative road frames')

# Keep rollback and optional ring configurations compilable.
for i, defines in enumerate((['CAR_RING_ABC_ENABLE=0'], ['CAR_ISLAND_DETECT=0'],
                            ['CAR_RING_AIM_RULE_A=0'], ['CAR_RING_ZONE_DETECT=0'],
                            ['CAR_RING_AIM_ENABLE=0', 'CAR_RING_AIM_TELEMETRY=0'])):
    subprocess.run(common + ['-D'+d for d in defines] +
                   ['-c', str(root/'user/car_image.c'), '-o', str(out/f'image_{i}.o')],
                   env=env, check=True)
print('PASS: 5 optional image configurations')
