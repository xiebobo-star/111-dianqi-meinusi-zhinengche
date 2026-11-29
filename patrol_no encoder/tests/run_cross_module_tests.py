"""Check integrated cross-intersection recognition against supplied v1 replay results."""
import argparse
import hashlib
import json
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
    parser.error('Keep generated files outside the ADS project.')
cc = shutil.which(args.cc)
if not cc:
    parser.error('C compiler not found')
out.mkdir(parents=True, exist_ok=True)
env = dict(os.environ)
env['PATH'] = str(Path(cc).parent) + os.pathsep + env.get('PATH', '')
exe = out/'cross_module.exe'
subprocess.run([cc, '-std=c99', '-O2', '-UNDEBUG', '-Wall', '-Wextra', '-Werror',
                '-Wno-unknown-pragmas', '-I'+str(root/'tests'), '-I'+str(root/'user'),
                str(root/'user/car_image.c'), '-x', 'c',
                str(root/'tests/cross_module_replay.c.txt'), '-o', str(exe)],
               env=env, check=True, timeout=60)
reference = json.loads((root/'tests/data/cross_module/reference.json').read_text(encoding='utf-8'))
frames = 0
for sequence in reference['sequences']:
    path = root/sequence['path']
    if hashlib.sha256(path.read_bytes()).hexdigest() != sequence['sha256']:
        raise RuntimeError(f'Input recording changed: {path}')
    actual = subprocess.run([str(exe), str(path)], env=env, check=True,
                            stdout=subprocess.PIPE, timeout=30).stdout.decode('ascii').splitlines()
    if actual != sequence['expected']:
        raise AssertionError(f'Cross-module output differs from supplied v1: {path}')
    frames += len(actual)
print(f'PASS: {frames} supplied cross-intersection frames match v1 thresholds, errors, row boundaries/centers/candidates and entrance diagnostics')
