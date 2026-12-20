"""Authenticated TCP byte transport. No robot protocol or automatic reconnect."""
from contextlib import ExitStack
import json
import math
from pathlib import Path
import re
import socket
import sys
import time


class BridgeError(OSError):
    pass


UART_BAUDS = (115200, 1000000)


def load_config(path, *, include_uart_baud=False):
    config = json.loads(Path(path).read_text(encoding='utf-8-sig'))
    allowed = {'host', 'port', 'token', 'timeout', 'connect_timeout', 'write_timeout', 'uart_baud'}
    if not isinstance(config, dict) or set(config) - allowed:
        raise ValueError('unexpected field in bridge config')
    if 'uart_baud' in config and (
        type(config['uart_baud']) is not int or config['uart_baud'] not in UART_BAUDS
    ):
        raise ValueError('uart_baud must be 115200 or 1000000')
    if not include_uart_baud:
        config.pop('uart_baud', None)
    if not isinstance(config.get('host'), str) or not config['host'].strip():
        raise ValueError('bridge host is required')
    if not isinstance(config.get('token'), str) or not re.fullmatch('[0-9a-fA-F]{64}', config['token']):
        raise ValueError('bridge token must be 64 hexadecimal characters')
    port = config.get('port', 3333)
    if type(port) is not int or not 1 <= port <= 65535:
        raise ValueError('bridge port must be 1..65535')
    for key, default in [('timeout', .05), ('connect_timeout', 3), ('write_timeout', 2)]:
        value = config.get(key, default)
        if type(value) not in (int, float) or not math.isfinite(value) or not 0 < value <= 60:
            raise ValueError(key + ' must be finite and in (0,60] seconds')
    return config


class TCPTransport:
    def __init__(self, host, token, port=3333, timeout=.05, connect_timeout=3,
                 write_timeout=2, *, _socket=None):
        # Validate direct construction with the same rules as config loading.
        if not isinstance(host, str) or not host.strip():
            raise ValueError('bridge host is required')
        if type(port) is not int or not 1 <= port <= 65535:
            raise ValueError('bridge port must be 1..65535')
        if not isinstance(token, str) or not re.fullmatch('[0-9a-fA-F]{64}', token):
            raise ValueError('bridge token must be 64 hexadecimal characters')
        for value in (timeout, connect_timeout, write_timeout):
            if type(value) not in (int, float) or not math.isfinite(value) or not 0 < value <= 60:
                raise ValueError('timeouts must be finite and in (0,60] seconds')
        self.timeout, self.write_timeout = timeout, write_timeout
        self._pending = bytearray()
        self._socket = _socket or socket.create_connection((host, port), connect_timeout)
        try:
            if _socket is None:
                self._socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._send_all(('HUIYA1 ' + token.lower() + '\n').encode('ascii'), connect_timeout)
            deadline = time.monotonic() + connect_timeout
            response = bytearray()
            while b'\n' not in response:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('bridge authentication timeout')
                self._socket.settimeout(remaining)
                part = self._socket.recv(4096)
                if not part:
                    raise BridgeError('bridge disconnected during authentication')
                response.extend(part)
                if b'\n' not in response and len(response) > 128:
                    raise BridgeError('invalid bridge authentication response')
            line, tail = response.split(b'\n', 1)
            if line != b'OK':
                raise BridgeError('bridge authentication rejected')
            self._pending.extend(tail)
        except BaseException:
            self.close()
            raise

    @classmethod
    def from_config(cls, path):
        from .recorder import RecorderClient, RecorderRejected

        config = load_config(path, include_uart_baud=True)
        explicit = 'uart_baud' in config
        baud = config.pop('uart_baud', UART_BAUDS[0])
        if config.get('port', 3333) == 3334:
            raise ValueError('ロボットとの接続先に M5 の管理ポート 3334 は使えません')
        # The management session stays open until raw TCP is authenticated.
        # Another TCP client cannot intervene, and M5 refuses changes while
        # the raw connection is active.
        with ExitStack() as links:
            try:
                management = links.enter_context(cls(**(config | {'port': 3334})))
                RecorderClient(management).set_baud(baud)
            except RecorderRejected as error:
                if error.code == 'uart_busy':
                    if explicit:
                        raise BridgeError('M5 の UART は使用中です。先に開いた接続を閉じてください') from error
                    print('警告：M5 の UART は使用中です。速度を確かめられません。115200 bit/s として続けます。', file=sys.stderr)
                elif error.code != 'unsupported':
                    raise
                elif baud != UART_BAUDS[0]:
                    raise BridgeError('M5 のファームウェアが古く、UART の速度切替えに未対応です') from error
            except OSError as error:
                if explicit:
                    raise BridgeError('M5 の管理ポート 3334 に接続できず、指定した UART 速度を確認できません') from error
                print('警告：M5 の管理ポート 3334 で速度を確かめられません。115200 bit/s として続けます。', file=sys.stderr)
            data = cls(**config)
            data.robot_baud = baud
            return data

    def read_available(self, size):
        return self.read(size)

    def _send_all(self, data, timeout):
        if self._socket is None:
            raise BridgeError('bridge transport is closed')
        deadline = time.monotonic() + timeout
        offset = 0
        try:
            while offset < len(data):
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('bridge write timeout; delivery uncertain')
                self._socket.settimeout(remaining)
                count = self._socket.send(memoryview(data)[offset:])
                if count <= 0:
                    raise BridgeError('bridge disconnected during write; delivery uncertain')
                offset += count
        except OSError:
            self.close()
            raise
        return offset

    def write(self, data):
        return self._send_all(bytes(data), self.write_timeout)

    def read(self, size=1):
        if type(size) is not int or size < 0:
            raise ValueError('size must be a nonnegative integer')
        if self._socket is None:
            raise BridgeError('bridge transport is closed')
        if size == 0:
            return b''
        if self._pending:
            result = bytes(self._pending[:size])
            del self._pending[:size]
            return result
        self._socket.settimeout(self.timeout)
        try:
            result = self._socket.recv(size)
        except socket.timeout:
            return b''
        except OSError:
            self.close()
            raise
        if not result:
            self.close()
            raise BridgeError('bridge disconnected')
        return result

    def close(self):
        sock, self._socket = self._socket, None
        if sock is not None:
            sock.close()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
