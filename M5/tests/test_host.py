from contextlib import redirect_stderr
import io
import json
import socket
import sys
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'host'))
from m5debug import TCPTransport, BridgeError
TOKEN = 'a' * 64

class FakeSocket:
    def __init__(self, chunks, partial=10000):
        self.chunks, self.partial = list(chunks), partial
        self.sent = bytearray()
        self.closed = False
    def settimeout(self, value): pass
    def send(self, data):
        n = min(len(data), self.partial)
        self.sent.extend(data[:n])
        return n
    def recv(self, size):
        chunk = self.chunks.pop(0)
        if isinstance(chunk, BaseException): raise chunk
        if len(chunk) > size:
            self.chunks.insert(0, chunk[size:])
        return chunk[:size]
    def close(self): self.closed = True
    def setsockopt(self, *_args): pass

class TransportTests(unittest.TestCase):
    def test_baud_config_selects_rate_before_raw_authentication(self):
        for requested, actual in ((115200, 115201), (1000000, 1000000)):
            with self.subTest(baud=requested), tempfile.TemporaryDirectory() as directory:
                config = Path(directory) / 'bridge.json'
                config.write_text(json.dumps(dict(host='m5', token=TOKEN, uart_baud=requested)))
                reply = json.dumps(dict(requested_baud=requested, actual_baud=actual)).encode() + b'\n'
                control = FakeSocket([b'OK\n', reply])
                raw = FakeSocket([b'OK\n'])

                def connect(address, _timeout):
                    if address[1] == 3334:
                        return control
                    self.assertFalse(control.closed)
                    self.assertTrue(control.sent.endswith(f'BAUD {requested}\n'.encode()))
                    self.assertEqual(address, ('m5', 3333))
                    return raw

                with patch('m5debug.transport.socket.create_connection', side_effect=connect):
                    with TCPTransport.from_config(config):
                        self.assertTrue(control.closed)
                        self.assertTrue(raw.sent.startswith(b'HUIYA1 '))

    def test_failed_baud_readback_prevents_raw_connection(self):
        control = FakeSocket([b'OK\n', b'{"requested_baud":1000000,"actual_baud":115201}\n'])
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / 'bridge.json'
            config.write_text(json.dumps(dict(host='m5', token=TOKEN, uart_baud=1000000)))
            with patch('m5debug.transport.socket.create_connection', return_value=control) as dial:
                with self.assertRaisesRegex(ValueError, 'baud readback'):
                    TCPTransport.from_config(config)
                self.assertEqual(dial.call_count, 1)
        self.assertTrue(control.closed)

    def test_connection_without_baud_restores_115200_after_high_speed(self):
        controls = [
            FakeSocket([b'OK\n', b'{"requested_baud":1000000,"actual_baud":1000000}\n']),
            FakeSocket([b'OK\n', b'{"requested_baud":115200,"actual_baud":115201}\n']),
        ]
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / 'bridge.json'
            raw1, raw2 = FakeSocket([b'OK\n']), FakeSocket([b'OK\n'])
            with patch('m5debug.transport.socket.create_connection', side_effect=[controls[0], raw1, controls[1], raw2]):
                for fields in ({'uart_baud': 1000000}, {}):
                    config.write_text(json.dumps(dict(host='m5', token=TOKEN, **fields)))
                    with TCPTransport.from_config(config) as port:
                        self.assertEqual(port.robot_baud, fields.get('uart_baud', 115200))
        self.assertTrue(controls[0].sent.endswith(b'BAUD 1000000\n'))
        self.assertTrue(controls[1].sent.endswith(b'BAUD 115200\n'))

    def test_legacy_bridge_fallback_and_busy_are_distinct(self):
        for config_baud, code, message in (
            (115200, 'unsupported', None),
            (1000000, 'unsupported', '古く'),
            (115200, 'uart_busy', '使用中'),
        ):
            with self.subTest(baud=config_baud, code=code), tempfile.TemporaryDirectory() as directory:
                config = Path(directory) / 'bridge.json'
                config.write_text(json.dumps(dict(host='m5', token=TOKEN, uart_baud=config_baud)))
                control = FakeSocket([b'OK\n', json.dumps(dict(error=code)).encode() + b'\n'])
                with patch('m5debug.transport.socket.create_connection', side_effect=[control, FakeSocket([b'OK\n'])]):
                    if message:
                        with self.assertRaisesRegex(BridgeError, message):
                            TCPTransport.from_config(config)
                    else:
                        with TCPTransport.from_config(config) as port:
                            self.assertEqual(port.robot_baud, 115200)

    def test_unavailable_management_port_only_falls_back_when_baud_is_implicit(self):
        for unavailable in (
            lambda: ConnectionRefusedError(),
            lambda: FakeSocket([b'']),
            lambda: FakeSocket([b'OK\n', b'{"error":"uart_busy"}\n']),
        ):
            for baud in (None, 115200, 1000000):
                with self.subTest(unavailable=unavailable, baud=baud), tempfile.TemporaryDirectory() as directory:
                    config = Path(directory) / 'bridge.json'
                    fields = {} if baud is None else dict(uart_baud=baud)
                    config.write_text(json.dumps(dict(host='m5', token=TOKEN, **fields)))
                    raw = FakeSocket([b'OK\n'])
                    warning = io.StringIO()
                    with patch('m5debug.transport.socket.create_connection',
                               side_effect=[unavailable(), raw]) as dial, redirect_stderr(warning):
                        if baud is None:
                            with TCPTransport.from_config(config) as port:
                                self.assertEqual(port.robot_baud, 115200)
                            self.assertIn('115200 bit/s として続けます', warning.getvalue())
                            self.assertEqual([call.args[0][1] for call in dial.call_args_list], [3334, 3333])
                        else:
                            with self.assertRaisesRegex(BridgeError, '3334|使用中'):
                                TCPTransport.from_config(config)
                            self.assertEqual(dial.call_count, 1)
                            self.assertEqual(warning.getvalue(), '')

    def test_fragmented_handshake_and_binary_tail(self):
        sock = FakeSocket([b'O', b'K\n\x00\xffA'], partial=3)
        with TCPTransport('unused', TOKEN, _socket=sock) as port:
            self.assertEqual(sock.sent, ('HUIYA1 ' + TOKEN + '\n').encode())
            self.assertEqual(port.read(2), b'\x00\xff')
            self.assertEqual(port.read(2), b'A')
            self.assertEqual(port.write(b'\0\xff'), 2)
        self.assertTrue(sock.closed)
    def test_uppercase_token_normalized(self):
        sock = FakeSocket([b'OK\n'])
        with TCPTransport('unused', TOKEN.upper(), _socket=sock):
            self.assertEqual(sock.sent, ('HUIYA1 ' + TOKEN + '\n').encode())
    def test_reject(self):
        sock = FakeSocket([b'ERR AUTH\n'])
        with self.assertRaises(BridgeError): TCPTransport('unused', TOKEN, _socket=sock)
        self.assertTrue(sock.closed)
    def test_disconnect_handshake(self):
        with self.assertRaises(BridgeError): TCPTransport('unused', TOKEN, _socket=FakeSocket([b'']))
    def test_handshake_timeout(self):
        sock = FakeSocket([socket.timeout()])
        with self.assertRaises(TimeoutError): TCPTransport('unused', TOKEN, _socket=sock)
        self.assertTrue(sock.closed)
    def test_timeout_is_empty_read_disconnect_is_failure(self):
        sock = FakeSocket([b'OK\n', socket.timeout(), b''])
        port = TCPTransport('unused', TOKEN, _socket=sock)
        self.assertEqual(port.read(1), b'')
        with self.assertRaises(BridgeError): port.read(1)
        with self.assertRaises(BridgeError): port.write(b'x')
    def test_zero_send_fails_closed(self):
        sock = FakeSocket([b'OK\n'])
        port = TCPTransport('unused', TOKEN, _socket=sock)
        sock.partial = 0
        with self.assertRaises(BridgeError): port.write(b'x')
        self.assertTrue(sock.closed)
    def test_partial_write_timeout_fails_closed(self):
        sock = FakeSocket([b'OK\n'])
        port = TCPTransport('unused', TOKEN, _socket=sock)
        def fail(data): raise socket.timeout('uncertain write')
        sock.send = fail
        with self.assertRaises(TimeoutError): port.write(b'x')
        self.assertTrue(sock.closed)
    def test_oversized_auth_rejected(self):
        with self.assertRaises(BridgeError): TCPTransport('unused', TOKEN, _socket=FakeSocket([b'x'*129]))
    def test_invalid_token(self):
        with self.assertRaises(ValueError): TCPTransport('unused', 'bad')

if __name__ == '__main__': unittest.main()
