"""Local guard tests only: fake RPC and synthetic ELF, no hardware/network."""
from pathlib import Path
import struct
import tempfile
import unittest
from unittest import mock

import speed_test as probe


class FakeRpc:
    def __init__(self):
        self.memory = {}
        self.writes = []
        self.state = 'running'
        self.store(probe.UART, [13, 0, 0, 0x4bf, 0, 0, 0])
        for stream in probe.STREAMS:
            self.store(stream, [0x400, 0, 0, 0, 0, 0x21])
        self.store(0x40020808, [41, 42])
        self.store(0xE000E100, [probe.IRQ_BITS | 0x80])

    def store(self, address, words):
        for i, value in enumerate(words):
            self.memory[address + 4 * i] = value

    def read(self, address, count=1):
        return [self.memory.get(address + 4 * i, 0) for i in range(count)]

    def call(self, command):
        if command != 'set t [target current]; $t curstate':
            raise AssertionError(f'unexpected Tcl command: {command}')
        return self.state

    def write(self, address, values):
        self.writes.append((address, list(values)))
        self.store(address, values)


class SnapshotGuards(unittest.TestCase):
    def setUp(self):
        self.rpc = FakeRpc()

    def reject(self, text):
        with self.assertRaisesRegex(RuntimeError, text):
            probe.snapshot(self.rpc)
        self.assertEqual(self.rpc.writes, [], 'guard failure must precede any mutation')

    def test_valid_snapshot_is_read_only(self):
        before = dict(self.rpc.memory)
        saved = probe.snapshot(self.rpc)
        self.assertEqual(saved['uart'], [13, 0, 0, 0x4bf, 0, 0, 0])
        self.assertEqual(saved['dmamux'], [41, 42])
        self.assertEqual(self.rpc.memory, before)
        self.assertEqual(self.rpc.writes, [])

    def test_nonrunning_target_rejected(self):
        self.rpc.state = 'halted'
        self.reject('already be running')

    def test_motor_moe_each_side_rejected(self):
        for address in [0x40010044, 0x40010444]:
            with self.subTest(address=hex(address)):
                self.rpc = FakeRpc()
                self.rpc.store(address, [0x8000])
                self.reject('Motor|motor')

    def test_each_active_dma_stream_rejected(self):
        for stream in probe.STREAMS:
            with self.subTest(stream=hex(stream)):
                self.rpc = FakeRpc()
                self.rpc.store(stream, [0x401])
                self.reject('already owned')

    def test_uart_owner_and_baud_changes_rejected(self):
        for offset, value in [(0, 0x1d), (8, 0x40), (12, 1234)]:
            with self.subTest(offset=offset):
                self.rpc = FakeRpc()
                self.rpc.store(probe.UART + offset, [value])
                self.reject('owner/config changed')

    def test_uart_cr2_gtpr_changes_rejected(self):
        for offset in [4, 16]:
            with self.subTest(offset=offset):
                self.rpc = FakeRpc()
                self.rpc.store(probe.UART + offset, [1])
                self.reject('CR2/GTPR')

    def test_wrong_dmamux_request_or_sync_rejected(self):
        for words in [[42, 41], [41 | (1 << 16), 42], [41, 43]]:
            with self.subTest(words=words):
                self.rpc = FakeRpc()
                self.rpc.store(0x40020808, words)
                self.reject('DMAMUX')

    def test_test_stream_pending_irq_or_dma_flag_rejected(self):
        for address, value in [(0xE000E200, 1 << 13), (0xE000E200, 1 << 14),
                               (probe.DMA, 1 << 16), (probe.DMA, 1 << 27)]:
            with self.subTest(address=hex(address), value=value):
                self.rpc = FakeRpc()
                self.rpc.store(address, [value])
                self.reject('preexisting test-stream')

    def test_unrelated_dma_flags_and_irq_not_cleared(self):
        self.rpc.store(probe.DMA, [1 << 5])
        self.rpc.store(0xE000E200, [1 << 11])
        saved = probe.snapshot(self.rpc)
        self.assertEqual(saved['dma_lisr'], 1 << 5)
        self.assertEqual(self.rpc.writes, [])

    def test_initial_uart_error_clear_is_explicit_and_narrow(self):
        self.rpc.store(probe.UART + 0x1c, [0x00800000 | 0xf])
        saved = probe.snapshot(self.rpc)
        self.assertTrue(saved['initial_error_cleared'])
        self.assertEqual(saved['uart_isr'], 0x0080000f, 'evidence must retain original error bits')
        self.assertEqual(self.rpc.writes, [(probe.UART + 0x18, [8]), (probe.UART + 0x20, [15])])

    def test_initial_uart_errors_not_cleared_before_safety_guards(self):
        self.rpc.store(probe.UART + 0x1c, [15])
        self.rpc.store(0x40010044, [0x8000])
        self.reject('motor output')


def synthetic_elf(*, ahb=0x30000000, ahb_size=0xbc0, extra_load=None):
    payload = bytes((i * 17 + 3) & 255 for i in range(1024))
    data = bytearray(0x800)
    identity = b'\x7fELF\x01\x01\x01' + bytes(9)
    struct.pack_into('<16sHHIIIIIHHHHHH', data, 0, identity, 2, 40, 1,
                     0x08000000, 52, 0x100, 0, 52, 32,
                     2 if extra_load is not None else 1, 40, 3, 0)
    struct.pack_into('<IIIIIIII', data, 52, 1, 0x400, 0x08000000, 0x08000000,
                     len(payload), len(payload), 5, 4)
    if extra_load is not None:
        struct.pack_into('<IIIIIIII', data, 84, 1, 0, extra_load, extra_load, 0, 64, 6, 4)
    # Null, FLASH executable section, and allocated NOBITS AHB section.
    struct.pack_into('<IIIIIIIIII', data, 0x100 + 40, 0, 1, 6, 0x08000000,
                     0x400, len(payload), 0, 0, 4, 0)
    struct.pack_into('<IIIIIIIIII', data, 0x100 + 80, 0, 8, 3, ahb,
                     0, ahb_size, 0, 0, 32, 0)
    data[0x400:] = payload
    return data, payload


class ScratchGuards(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.directory = Path(self.temp.name)
        self.elf, self.map, self.flash = [self.directory / x for x in ['fixture.elf', 'fixture.map', 'flash.bin']]
        self.map.write_text('.dma_ram 0x30000000 0xbc0\n')
        self.write_fixture()

    def write_fixture(self, **options):
        elf, flash = synthetic_elf(**options)
        self.elf.write_bytes(elf)
        self.flash.write_bytes(flash)

    def verify(self, override=False):
        return probe.verify_unused(self.elf, self.map, self.flash, override)

    def test_safe_matching_fixture(self):
        proof = self.verify()
        self.assertTrue(proof['firmware_matches_elf'])
        self.assertEqual(proof['flash_compared_bytes'], 1024)
        self.assertEqual(proof['scratch'], [[0x30010000, 16384], [0x30014000, 16384]])

    def test_allocated_scratch_section_rejected_even_with_override(self):
        self.write_fixture(ahb=probe.TX_ADDRESS)
        for override in [False, True]:
            with self.subTest(override=override), self.assertRaises(ValueError):
                self.verify(override)

    def test_load_segment_scratch_overlap_rejected_even_with_override(self):
        self.write_fixture(extra_load=probe.RX_ADDRESS)
        for override in [False, True]:
            with self.subTest(override=override), self.assertRaisesRegex(ValueError, 'LOAD segment'):
                self.verify(override)

    def test_lower32k_contract_overrun_rejected(self):
        self.write_fixture(ahb_size=0x8001)
        with self.assertRaisesRegex(ValueError, 'lower32KiB'):
            self.verify(True)

    def test_default_rejects_mismatched_flash(self):
        data = bytearray(self.flash.read_bytes())
        data[17] ^= 0x80
        self.flash.write_bytes(data)
        with self.assertRaisesRegex(ValueError, 'does not match current Flash'):
            self.verify()
        proof = self.verify(True)
        self.assertFalse(proof['firmware_matches_elf'])
        self.assertTrue(proof['unmatched_fixed_ram_contract_override'])
        self.assertEqual(proof['mismatched_load_segments'], [0])

    def test_default_rejects_short_flash(self):
        self.flash.write_bytes(bytes(5))
        with self.assertRaisesRegex(ValueError, 'does not match current Flash'):
            self.verify()

    def test_map_must_show_dma_allocation_evidence(self):
        self.map.write_text('unrelated memory map\n')
        with self.assertRaisesRegex(ValueError, 'allocation evidence'):
            self.verify(True)


if __name__ == '__main__':
    # Fail immediately if a guard accidentally acquires a real hardware path.
    with mock.patch.object(probe.socket, 'create_connection', side_effect=AssertionError('network forbidden in unit tests')), \
         mock.patch.object(probe.subprocess, 'Popen', side_effect=AssertionError('hardware process forbidden in unit tests')):
        unittest.main(verbosity=2)
