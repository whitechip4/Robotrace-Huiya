"""Bridge authentication status, passive binary capture, explicit UART loopback."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import time

from .transport import TCPTransport, load_config
from .recorder import RecorderClient


def open_usb(serial_module, name):
    # Set modem lines before opening: asserting them can reset ESP32 and erase PSRAM.
    port = serial_module.Serial(port=None, baudrate=115200, timeout=.05,
                                write_timeout=2, xonxoff=False, rtscts=False)
    try:
        port.dtr = False
        port.rts = False
        port.port = name
        port.open()
        return port
    except BaseException:
        port.close()
        raise


def positive(value):
    value = float(value)
    if not 0 < value <= 3600:
        raise argparse.ArgumentTypeError('duration must be in (0,3600] seconds')
    return value


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    connection = parser.add_mutually_exclusive_group(required=True)
    connection.add_argument('--config', type=Path)
    connection.add_argument('--usb-port', help='USB recorder control only (115200 baud)')
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('status', help='authenticate only; does not probe robot or send UART bytes')
    capture = sub.add_parser('capture', help='receive UART bytes without transmitting')
    capture.add_argument('--output-dir', required=True, type=Path)
    capture.add_argument('--seconds', type=positive, default=10)
    loop = sub.add_parser('loopback', help='transmits binary test bytes; isolate robot first')
    loop.add_argument('--confirm-loopback', required=True, action='store_true',
                      help='confirm physical TX/RX jumper or dedicated firmware loopback test mode')
    sub.add_parser('record-info')
    sub.add_parser('record-stop')
    start = sub.add_parser('record-start', help='clear old capture and start a new generation')
    start.add_argument('--confirm-clear', required=True, action='store_true')
    dump = sub.add_parser('record-dump', help='freeze and retrieve capture; remains frozen afterwards')
    dump.add_argument('--output-dir', required=True, type=Path)
    args = parser.parse_args(argv)
    recording = args.command.startswith('record-')
    if args.usb_port and not recording:
        parser.error('--usb-port supports only record-* commands')
    try:
        if args.usb_port:
            try:
                import serial
            except ImportError:
                parser.error('USB control requires pyserial==3.5')
            transport = open_usb(serial, args.usb_port)
        else:
            config = load_config(args.config)
            if recording:
                config['port'] = 3334
            transport = TCPTransport(**config)
        with transport as port:
            if recording:
                client = RecorderClient(port)
                if args.command == 'record-dump':
                    print(str(client.dump(args.output_dir)))
                else:
                    command = {'record-info': 'INFO', 'record-stop': 'STOP', 'record-start': 'START'}[args.command]
                    print(json.dumps(client.info(command), indent=2))
            elif args.command == 'status':
                print(json.dumps({'authenticated': True, 'host': config['host'],
                                  'port': config.get('port', 3333), 'robot_probed': False}))
            elif args.command == 'loopback':
                payload = bytes(range(256))
                port.write(payload)
                received = bytearray()
                deadline = time.monotonic() + 3
                while len(received) < len(payload) and time.monotonic() < deadline:
                    received.extend(port.read(len(payload) - len(received)))
                if received != payload:
                    raise OSError('loopback mismatch or deadline exceeded')
                print(json.dumps({'loopback_bytes': len(payload), 'matched': True}))
            else:
                args.output_dir.mkdir(parents=True, exist_ok=True)
                started = datetime.now(timezone.utc)
                base = args.output_dir / started.strftime('uart-%Y%m%dT%H%M%S.%fZ')
                target = Path(str(base) + '.bin')
                metadata = dict(started_utc=started.isoformat(), host=config['host'],
                                port=config.get('port', 3333), requested_seconds=args.seconds,
                                direction='uart_rx', complete=False, bytes=0)
                digest = hashlib.sha256()
                try:
                    with target.open('xb') as output:
                        deadline = time.monotonic() + args.seconds
                        while time.monotonic() < deadline:
                            data = port.read(4096)
                            output.write(data)
                            digest.update(data)
                            metadata['bytes'] += len(data)
                    metadata['complete'] = True
                finally:
                    metadata.update(ended_utc=datetime.now(timezone.utc).isoformat(),
                                    sha256=digest.hexdigest(), file=target.name)
                    Path(str(base) + '.json').write_text(json.dumps(metadata, indent=2), encoding='utf-8')
                print(str(target))
    except (OSError, ValueError) as error:
        parser.exit(1, f'{error}\n')
