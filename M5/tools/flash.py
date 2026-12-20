"""Explicit M5 USB upload with fixed esptool 4.5.1; never builds implicitly."""
import argparse
from pathlib import Path
import subprocess
import sys
from importlib.metadata import version

ROOT = Path(__file__).resolve().parents[1]

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    diagnostic = parser.add_mutually_exclusive_group()
    diagnostic.add_argument('--diagnostic-loopback', action='store_true',
                        help='only with every external GPIO disconnected; restore normal image afterwards')
    diagnostic.add_argument('--diagnostic-baud-test', action='store_true',
                        help='wired bench only: independently configure idle robot UART; restore normal afterwards')
    args = parser.parse_args()
    if version('esptool') != '4.5.1':
        parser.error('install toolchain/flash-requirements.txt (esptool==4.5.1)')
    env = ('stickc-plus2-loopback' if args.diagnostic_loopback else
           'stickc-plus2-baud-test' if args.diagnostic_baud_test else 'stickc-plus2')
    build = ROOT / '.pio/build' / env
    images = [('0x1000', build/'bootloader.bin'), ('0x8000', build/'partitions.bin'),
              ('0x10000', build/'firmware.bin')]
    if not all(path.is_file() for _, path in images):
        parser.error('build the selected image first with tools/build.py')
    # Partition table has no OTA state dependency for a first factory boot;
    # application selection is still normalized with the pinned boot_app0 below.
    boot_app = build / 'boot_app0.bin'
    if not boot_app.is_file():
        parser.error('boot_app0.bin missing; build via the Makefile')
    images.insert(2, ('0xe000', boot_app))
    command = [sys.executable, '-m', 'esptool', '--chip', 'esp32', '--port', args.port,
               '--baud', '460800', 'write_flash', '-z', '--flash_mode', 'dio',
               '--flash_freq', '40m', '--flash_size', '8MB']
    for offset, path in images:
        command.extend([offset, str(path)])
    subprocess.run(command, check=True)

if __name__ == '__main__':
    main()
