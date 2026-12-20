"""Finite SWD-configured UART DMA throughput probe. Never halts/resets/flashes.

One invocation tests one baud, after the operator independently configures M5.
OpenOCD and TCP operations have deadlines. Ctrl-C still attempts restoration.
"""
from pathlib import Path
import argparse
import hashlib
import json
import random
import socket
import struct
import subprocess
import sys
import threading
import time

RATES = [115200, 460800, 921600, 1500000, 2000000, 3000000, 4000000, 5000000]
UART = 0x40011000
DMA = 0x40020000
STREAMS = [DMA + 0x40, DMA + 0x58]
TX_ADDRESS, RX_ADDRESS, SIZE = 0x30010000, 0x30014000, 16384
FLAGS = 0x0F7D0000
IRQ_BITS = (1 << 13) | (1 << 14)


def verify_unused(elf, map_path, flash_image, allow_unmatched=False):
    data = elf.read_bytes()
    if data[:6] != b'\x7fELF\x01\x01':
        raise ValueError('expected ELF32 little endian')
    header = struct.unpack_from('<16sHHIIIIIHHHHHH', data)
    shoff, shsize, shnum = header[6], header[11], header[12]
    if shsize != 40 or not shnum:
        raise ValueError('unsupported section headers')
    occupied = []
    for i in range(shnum):
        _, kind, flags, address, _, size, *_ = struct.unpack_from('<IIIIIIIIII', data, shoff + i * shsize)
        if flags & 2 and size:
            occupied.append([address, address + size, kind])
            if address < 0x30048000 and address + size > 0x30000000 and address + size > 0x30008000:
                raise ValueError('AHB allocation exceeds fixed lower32KiB contract')
            if address < RX_ADDRESS + SIZE and address + size > TX_ADDRESS:
                raise ValueError(f'scratch intersects ELF SHF_ALLOC section {i}: {address:#x}+{size:#x}')
    # Account for loadable segments as well: an ELF may reserve more than sections.
    phoff, phsize, phnum = header[5], header[9], header[10]
    flash = flash_image.read_bytes()
    compared = 0
    mismatch = []
    for i in range(phnum):
        if phsize != 32:
            raise ValueError('unsupported program headers')
        kind, offset, virtual, physical, filesize, memsize, _, _ = struct.unpack_from('<IIIIIIII', data, phoff + i * phsize)
        if kind == 1 and virtual < RX_ADDRESS + SIZE and virtual + memsize > TX_ADDRESS:
            raise ValueError(f'scratch intersects LOAD segment {i}')
        if kind == 1 and filesize and 0x08000000 <= physical < 0x08100000:
            start = physical - 0x08000000
            if start + filesize > len(flash) or flash[start:start + filesize] != data[offset:offset + filesize]:
                mismatch.append(i)
            else:
                compared += filesize
    if mismatch and not allow_unmatched:
        raise ValueError(f'ELF does not match current Flash segments {mismatch}; exact ELF required by default')
    if compared < 1024 and not allow_unmatched:
        raise ValueError('no substantial Flash LOAD comparison possible')
    map_data = map_path.read_bytes()
    if b'.dma_ram' not in map_data or not any(address < 0x30048000 and end > 0x30000000 for address, end, _ in occupied):
        raise ValueError('map/ELF lack expected AHB SRAM allocation evidence')
    return {'elf_sha256': hashlib.sha256(data).hexdigest(), 'map_sha256': hashlib.sha256(map_data).hexdigest(),
            'current_flash_sha256': hashlib.sha256(flash).hexdigest(), 'flash_compared_bytes': compared,
            'firmware_matches_elf': not mismatch and compared >= 1024, 'mismatched_load_segments': mismatch,
            'unmatched_fixed_ram_contract_override': allow_unmatched,
            'scratch': [[TX_ADDRESS, SIZE], [RX_ADDRESS, SIZE]], 'alloc_sections': occupied}


class Rpc:
    def __init__(self, port):
        self.sock = socket.create_connection(('127.0.0.1', port), 1)
        self.sock.settimeout(3)
        self.pending = bytearray()
        self.transcript = []
        try:
            self.call('version')
        except Exception:
            self.sock.close()
            raise

    def call(self, command):
        # Catch Tcl errors explicitly. Responses are bounded by a socket deadline.
        wrapped = 'set c [catch {' + command + '} r]; format "%s %s" $c $r'
        self.sock.sendall(wrapped.encode() + b'\x1a')
        deadline = time.monotonic() + 5
        while b'\x1a' not in self.pending:
            self.sock.settimeout(max(.01, deadline - time.monotonic()))
            chunk = self.sock.recv(65536)
            if not chunk:
                raise ConnectionError('OpenOCD Tcl disconnected')
            self.pending.extend(chunk)
            if len(self.pending) > 1024 * 1024:
                raise ValueError('OpenOCD response too large')
        response, _, rest = self.pending.partition(b'\x1a')
        self.pending[:] = rest
        text = response.decode(errors='replace')
        self.transcript.append({'command': command, 'response': text})
        if not text.startswith('0 '):
            raise RuntimeError(text)
        return text[2:]

    def read(self, address, count=1):
        return [int(x, 0) for x in self.call(f'read_memory {address:#x} 32 {count}').split()]

    def write(self, address, values):
        self.call(f'write_memory {address:#x} 32 {{{" ".join(hex(v) for v in values)}}}')


def wait_bit(rpc, address, mask, wanted, seconds):
    # Poll rate is only supervision; no per-byte CPU/SWD traffic during UART burst.
    until = time.monotonic() + seconds
    while time.monotonic() < until:
        value = rpc.read(address)[0]
        if bool(value & mask) == wanted:
            return value
        time.sleep(.01)
    raise TimeoutError(f'poll {address:#x} mask {mask:#x}')


def disable_dma(rpc):
    rpc.write(UART + 8, [0])
    for stream in STREAMS:
        rpc.write(stream, [rpc.read(stream)[0] & ~1])
        wait_bit(rpc, stream, 1, False, 1)


def snapshot(rpc):
    state = rpc.call('set t [target current]; $t curstate').strip()
    if state != 'running':
        raise RuntimeError('target must already be running')
    registers = {'uart': rpc.read(UART, 7), 'streams': [rpc.read(s, 6) for s in STREAMS],
                 'dmamux': rpc.read(0x40020808, 2),
                 'nvic_iser0': rpc.read(0xE000E100)[0], 'dma_lisr': rpc.read(DMA)[0],
                 'uart_isr': rpc.read(UART + 0x1c)[0], 'nvic_ispr0': rpc.read(0xE000E200)[0],
                 'motor_moe': [rpc.read(x)[0] for x in [0x40010044, 0x40010444]]}
    if registers['uart'][0] != 13 or registers['uart'][2] != 0 or registers['uart'][3] != 0x4bf:
        raise RuntimeError('UART owner/config changed; expected CR1=d CR3=0 BRR=4bf')
    if registers['uart'][1] != 0 or registers['uart'][4] != 0:
        raise RuntimeError('unexpected CR2/GTPR configuration')
    if any(v & 0x8000 for v in registers['motor_moe']):
        raise RuntimeError('motor output enabled')
    if any(s[0] & 1 for s in registers['streams']):
        raise RuntimeError('DMA stream already owned')
    if registers['dmamux'] != [41, 42]:
        raise RuntimeError('unexpected USART1 DMAMUX requests/synchronization')
    if registers['dma_lisr'] & FLAGS or registers['nvic_ispr0'] & IRQ_BITS:
        raise RuntimeError('preexisting test-stream DMA flag/IRQ; cannot preserve pending event')
    if registers['uart_isr'] & 15:
        # Diagnostic-image boot can drive a temporary low on the external TX.
        # Preserve the before value in evidence; clear only after idle-owner
        # and motor guards pass, never count it as a transfer-time fault.
        rpc.write(UART + 0x18, [8])
        rpc.write(UART + 0x20, [15])
        registers['initial_error_cleared'] = True
    return registers


def configure(rpc, saved, baud):
    rpc.write(0xE000E180, [IRQ_BITS])  # Only stream2/3 IRQs; other DMA IRQs untouched.
    rpc.write(UART, [0])
    divisor = (140000000 + baud // 2) // baud
    if divisor < 16:
        raise ValueError('oversampling16 divisor below16')
    rpc.write(UART + 0x0c, [divisor])
    rpc.write(UART, [13])
    return 140000000 / divisor


def start_dma(rpc, saved, index, address, peripheral):
    stream = STREAMS[index]
    # Preserve channel/priority from generated config; byte, increment, normal,
    # no IRQ, no FIFO. Direction is RX=0/TX=1. DMA1 DMAMUX remains unchanged.
    original = saved['streams'][index][0]
    clear = 0x1f | (3 << 6) | (1 << 8) | (1 << 9) | (3 << 11) | (3 << 13) | (1 << 18) | (3 << 21) | (3 << 23)
    control = (original & ~clear) | (1 << 10) | (index << 6)
    rpc.write(stream, [control, SIZE, peripheral, address, 0, 0x21])
    rpc.write(DMA + 8, [0x003d0000 if index == 0 else 0x0f400000])
    rpc.write(stream, [control | 1])
    rpc.write(UART + 8, [1 << (6 + index)])


def finish_dma(rpc, index, timeout):
    stream = STREAMS[index]
    wait_bit(rpc, stream, 1, False, timeout)
    remaining = rpc.read(stream + 4)[0]
    lisr = rpc.read(DMA)[0]
    errors = lisr & (0x000d0000 if index == 0 else 0x03400000)
    if remaining or errors:
        raise RuntimeError(f'DMA incomplete/errors: NDTR={remaining}, LISR={lisr:#x}')
    uart_isr = rpc.read(UART + 0x1c)[0]
    if uart_isr & 15:
        raise RuntimeError(f'UART error: ISR={uart_isr:#x}')
    return {'ndtr': remaining, 'lisr': lisr, 'uart_isr': uart_isr}


def restore(rpc, saved):
    disable_dma(rpc)
    rpc.write(UART, [0])
    for address, words in zip(STREAMS, saved['streams']):
        rpc.write(address, words)
    rpc.write(DMA + 8, [FLAGS])  # Clear only newly generated stream2/3 flags.
    rpc.write(0xE000E280, [IRQ_BITS])
    rpc.write(UART + 0x20, [15])  # Only error W1C, known absent before the test.
    rpc.write(UART + 4, saved['uart'][1:])
    rpc.write(UART, [saved['uart'][0]])
    rpc.write(0xE000E100, [saved['nvic_iser0'] & IRQ_BITS])
    actual = {'uart': rpc.read(UART, 7), 'streams': [rpc.read(s, 6) for s in STREAMS],
              'nvic_iser0': rpc.read(0xE000E100)[0], 'motor_moe': [rpc.read(x)[0] for x in [0x40010044, 0x40010444]]}
    if actual['uart'] != saved['uart'] or actual['streams'] != saved['streams'] or ((actual['nvic_iser0'] ^ saved['nvic_iser0']) & IRQ_BITS):
        raise RuntimeError('REGISTER RESTORE MISMATCH')
    return actual


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baud', type=int, choices=RATES, required=True)
    parser.add_argument('--m5-baud-confirmed', type=int, required=True)
    parser.add_argument('--elf', type=Path, required=True)
    parser.add_argument('--map', type=Path, required=True)
    parser.add_argument('--flash-image', type=Path, required=True, help='independently read current application Flash starting08000000; must match ELF LOAD bytes')
    parser.add_argument('--allow-unmatched-fixed-ram-contract', action='store_true', help='explicit reviewed override: all relevant shipped linkers keep AHB upper96KiB unused, heap/stack in DTCM; backup/restore scratch mandatory')
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--host-module', type=Path, default=Path(__file__).resolve().parents[2] / 'host')
    parser.add_argument('--output-dir', type=Path, required=True, help='existing scratch/log directory, mounted as /work in the OpenOCD container')
    parser.add_argument('--openocd-command', type=Path, required=True, help='JSON argv list launching OpenOCD with speed.cfg, mounted /work')
    parser.add_argument('--port', type=int, default=6666)
    parser.add_argument('--seed', type=int, default=20261102)
    parser.add_argument('--prepare-only', action='store_true')
    args = parser.parse_args()
    if args.m5_baud_confirmed != args.baud:
        parser.error('M5 baud must be independently configured and match')
    work = args.output_dir.resolve()
    if not work.is_dir():
        parser.error('output-dir must exist and be mounted as /work')
    proof = verify_unused(args.elf, args.map, args.flash_image, args.allow_unmatched_fixed_ram_contract)
    result = {'baud_requested': args.baud, 'proof': proof, 'seed': args.seed, 'bytes': SIZE,
              'halt_reset_flash': False, 'restored': False, 'measurement': 'UART DMA bursts; SWD load/dump time excluded'}
    rng = random.Random(args.seed)
    payload = bytes(rng.randrange(256) for _ in range(SIZE))
    (work / 'tx.bin').write_bytes(payload)
    if args.prepare_only:
        print(json.dumps(result, indent=2)); return
    sys.path.insert(0, str(args.host_module))
    from m5debug.transport import TCPTransport, load_config
    process = None; rpc = None; saved = None; log = None; scratch_saved = False
    try:
        command = json.loads(args.openocd_command.read_text())
        if not isinstance(command, list) or not command or not all(isinstance(x, str) for x in command):
            raise ValueError('openocd command must be argv string list')
        log = (work / f'openocd-{args.baud}.log').open('w')
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        until = time.monotonic() + 12
        while True:
            try: rpc = Rpc(args.port); break
            except OSError:
                if process.poll() is not None or time.monotonic() >= until: raise
                time.sleep(.1)
        saved = snapshot(rpc)
        result['before'] = saved
        rpc.call('dump_image /work/scratch-before.bin 0x30010000 32768')
        backup = (work / 'scratch-before.bin').read_bytes()
        if len(backup) != 32768:
            raise ValueError('incomplete scratch backup')
        scratch_saved = True
        result['scratch_backup_sha256'] = hashlib.sha256(backup).hexdigest()
        result['baud_stm_actual'] = configure(rpc, saved, args.baud)
        timeout = min(12, max(3, SIZE * 10 / args.baud * 4))
        config = load_config(args.config); config.update(timeout=.05, write_timeout=timeout)
        with TCPTransport(**config) as link:
            rpc.call('load_image /work/tx.bin 0x30010000 bin')
            # TCP is authenticated before DMA starts. Dedicated receiver drains
            # Wi-Fi while SWD supervises DMA; no byte-at-a-time SWD TX.
            capture = bytearray(); read_errors = []; stop = threading.Event()
            def receiver():
                try:
                    until = time.monotonic() + timeout
                    while len(capture) < SIZE and time.monotonic() < until and not stop.is_set():
                        capture.extend(link.read(SIZE - len(capture)))
                except Exception as exc: read_errors.append(str(exc))
            reader = threading.Thread(target=receiver, daemon=True); reader.start()
            started = time.monotonic()
            try:
                start_dma(rpc, saved, 1, TX_ADDRESS, UART + 0x28)
                result['tx_dma'] = finish_dma(rpc, 1, timeout)
                reader.join(timeout + 1)
            finally:
                stop.set(); reader.join(1)
            elapsed = time.monotonic() - started
            result['tx'] = {'exact': bytes(capture) == payload, 'received': len(capture),
                            'elapsed_dma_command_to_pc_s': elapsed, 'pc_effective_Bps': len(capture) / elapsed,
                            'read_errors': read_errors, 'sha256': hashlib.sha256(capture).hexdigest()}
            (work / f'pc-rx-{args.baud}.bin').write_bytes(capture)
            disable_dma(rpc)
            # Drain RDR/errors before RX test; no untouched DMA flags are cleared.
            rpc.write(UART + 0x18, [8]); rpc.write(UART + 0x20, [15])
            start_dma(rpc, saved, 0, RX_ADDRESS, UART + 0x24)
            started = time.monotonic(); link.write(payload)
            result['rx_dma'] = finish_dma(rpc, 0, timeout)
            elapsed = time.monotonic() - started
            rpc.call(f'dump_image /work/stm-rx-{args.baud}.bin 0x30014000 {SIZE}')
            received = (work / f'stm-rx-{args.baud}.bin').read_bytes()
            result['rx'] = {'exact': received == payload, 'received': len(received),
                            'elapsed_host_send_to_dma_poll_s': elapsed, 'effective_Bps': SIZE / elapsed,
                            'sha256': hashlib.sha256(received).hexdigest()}
            result['after_transfer'] = {'dma_lisr': rpc.read(DMA)[0], 'uart_isr': rpc.read(UART + 0x1c)[0]}
    except BaseException as exc:
        result['error'] = f'{type(exc).__name__}: {exc}'
    finally:
        if saved is not None:
            try:
                disable_dma(rpc)
                if scratch_saved:
                    rpc.call('load_image /work/scratch-before.bin 0x30010000 bin')
                    rpc.call(f'dump_image /work/scratch-restored-{args.baud}.bin 0x30010000 32768')
                    actual = (work / f'scratch-restored-{args.baud}.bin').read_bytes()
                    result['scratch_restored'] = actual == backup
                    if actual != backup:
                        raise RuntimeError('SCRATCH RESTORE MISMATCH')
            except BaseException as exc: result['scratch_restore_error'] = f'{type(exc).__name__}: {exc}'
            # Always attempt register restore even if scratch restore failed.
            try: result['after_restore'] = restore(rpc, saved); result['restored'] = True
            except BaseException as exc: result['restore_error'] = f'{type(exc).__name__}: {exc}'
        if rpc:
            (work / f'rpc-{args.baud}.json').write_text(json.dumps(rpc.transcript, indent=2))
            try: rpc.call('shutdown')
            except Exception: pass
            rpc.sock.close()
        if process:
            try: process.wait(timeout=5)
            except subprocess.TimeoutExpired: process.terminate(); process.wait(timeout=5)
        if log: log.close()
        (work / f'result-{args.baud}.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))
    return 0 if result.get('restored') and result.get('scratch_restored') and result.get('tx', {}).get('exact') and result.get('rx', {}).get('exact') and 'error' not in result else 1


if __name__ == '__main__':
    raise SystemExit(main())
