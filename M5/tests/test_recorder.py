import json
from unittest import mock
from pathlib import Path
import sys
import tempfile
import unittest
import zlib
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'host'))
from m5debug.recorder import RecorderClient, RecorderRejected

class Peer:
    def __init__(self):
        self.data = b'\0binary\xff' * 200
        self.queue = bytearray(b'USB boot banner\n')
        self.commands = []
        self.corrupt = self.reset = self.partial = False
    def write(self, wire):
        cmd = wire.decode().strip(); self.commands.append(cmd)
        if cmd.startswith('READ '):
            _, gen, off, size = cmd.split(); off, size = int(off), int(size)
            data = self.data[off:off+size]
            header = dict(offset=off, length=size, crc32=f'{zlib.crc32(data):08x}')
            self.queue.extend(json.dumps(header).encode()+b'\n')
            if self.corrupt: data = b'x' * len(data)
            if self.partial: data = data[:3]
            self.queue.extend(data)
        else:
            info = dict(boot_id='boot2' if self.reset and self.commands.count('INFO') > 1 else 'boot1',
                        generation=1, capacity=4096, retained_bytes=len(self.data), total_bytes=len(self.data),
                        overwritten_bytes=0, skipped_bytes=0, recording=False, uart_errors=0, available=True)
            self.queue.extend(json.dumps(info).encode()+b'\n')
        return len(wire)
    def read(self, count):
        if not self.queue: raise OSError('disconnected')
        result = bytes(self.queue[:min(count,7)]); del self.queue[:len(result)]; return result

class RecorderTests(unittest.TestCase):
    def test_rejection_includes_code(self):
        peer = Peer()
        peer.write = lambda wire: len(wire)
        peer.queue = bytearray(b'{"error":"busy"}\n')
        with self.assertRaisesRegex(RecorderRejected, 'busy') as error:
            RecorderClient(peer).info('START')
        self.assertEqual(error.exception.code, 'busy')

    def test_dump_binary_crc_identity_and_freeze(self):
        peer = Peer()
        with tempfile.TemporaryDirectory() as directory:
            path = RecorderClient(peer).dump(directory)
            self.assertEqual(path.read_bytes(), peer.data)
            meta = json.loads(Path(str(path)+'.json').read_text())
            self.assertTrue(meta['complete'])
            self.assertEqual(peer.commands[0:2], ['STOP','INFO'])
            self.assertNotIn('START', peer.commands)
    def failure(self, flag):
        peer = Peer(); setattr(peer,flag,True)
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises((ValueError,OSError)): RecorderClient(peer).dump(directory)
            files = list(Path(directory).iterdir())
            self.assertEqual(len(files),2)
            self.assertEqual(len(list(Path(directory).glob('*.bin'))),0)
            meta = json.loads(next(Path(directory).glob('*.json')).read_text())
            self.assertFalse(meta['complete'])
    def test_crc_failure_retains_partial(self): self.failure('corrupt')
    def test_disconnect_retains_partial(self): self.failure('partial')
    def test_reset_retains_partial(self): self.failure('reset')
    def test_bad_range_never_sent(self):
        peer=Peer(); client=RecorderClient(peer)
        for args in [(1,-1,1),(1,0,1025),(1,0,0)]:
            with self.assertRaises(ValueError): client.read(*args)
        self.assertEqual(peer.commands,[])
    def test_banner_deadline_is_bounded(self):
        peer = Peer()
        client = RecorderClient(peer)
        with mock.patch('m5debug.recorder.time.monotonic', side_effect=[0, 10]):
            with self.assertRaises(TimeoutError): client.info()
    def test_mismatched_header_rejected(self):
        peer = Peer()
        peer.write = lambda wire: len(wire)
        peer.queue = bytearray(b'{"offset":1,"length":1,"crc32":"00000000"}\n')
        with self.assertRaises(ValueError): RecorderClient(peer).read(1,0,1)

if __name__ == '__main__': unittest.main()
