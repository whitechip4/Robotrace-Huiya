"""Portable Docker/Make entry point; Python 3.10+, Docker required."""
from pathlib import Path
import argparse
import hashlib
import subprocess

ROOT = Path(__file__).resolve().parents[1]

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('target', choices=['build', 'build-loopback', 'build-baud-test', 'test', 'versions'], default='build', nargs='?')
    args = parser.parse_args()
    key = b''.join((ROOT / name).read_bytes() for name in ['toolchain/Dockerfile', 'toolchain/requirements.lock'])
    image = 'm5debug-toolchain:' + hashlib.sha256(key).hexdigest()[:16]
    subprocess.run(['docker', 'build', '--platform', 'linux/amd64', '-f', 'toolchain/Dockerfile', '-t', image, '.'], cwd=ROOT, check=True)
    subprocess.run(['docker', 'run', '--rm', '--platform', 'linux/amd64', '-v', str(ROOT) + ':/workspace', '-v', 'm5debug-platformio:/opt/platformio', '-w', '/workspace', image, 'make', args.target], cwd=ROOT, check=True)

if __name__ == '__main__':
    main()
