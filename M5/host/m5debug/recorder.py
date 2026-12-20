"""PSRAM recorder control and verified frozen capture retrieval."""
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re
import time
import zlib


class RecorderRejected(ValueError):
    def __init__(self, code):
        super().__init__(f'recorder command rejected ({code})')
        self.code = code


class RecorderClient:
    def __init__(self, transport, timeout=5):
        self.transport, self.timeout = transport, timeout

    def _exact(self, count, deadline):
        result = bytearray()
        while len(result) < count:
            if time.monotonic() >= deadline:
                raise TimeoutError('recorder response timeout')
            part = self.transport.read(count - len(result))
            if part:
                result.extend(part)
        return bytes(result)

    def _json(self, deadline):
        while True:
            line = bytearray()
            while not line.endswith(b'\n'):
                line.extend(self._exact(1, deadline))
                if len(line) > 4096:
                    raise ValueError('recorder response line too long')
            if not line.lstrip().startswith(b'{'):
                continue  # USB boot banner; bounded by the same request deadline.
            reply = json.loads(line)
            if not isinstance(reply, dict):
                raise ValueError('recorder command rejected')
            if 'error' in reply:
                raise RecorderRejected(reply['error'])
            return reply

    def _command(self, command):
        wire = (command + '\n').encode('ascii')
        if self.transport.write(wire) != len(wire):
            raise OSError('partial recorder command write; result uncertain')
        deadline = time.monotonic() + self.timeout
        return self._json(deadline), deadline

    def info(self, command='INFO'):
        if command not in ('INFO', 'START', 'STOP'):
            raise ValueError('invalid recorder command')
        info, _ = self._command(command)
        required = ('generation', 'capacity', 'retained_bytes', 'total_bytes',
                    'overwritten_bytes', 'skipped_bytes', 'uart_errors')
        if ('boot_id' not in info or type(info.get('recording')) is not bool or
                type(info.get('available')) is not bool or
                any(type(info.get(k)) is not int or info[k] < 0 for k in required) or
                info['retained_bytes'] > info['capacity']):
            raise ValueError('invalid recorder metadata')
        return info

    def set_baud(self, baud):
        from .transport import UART_BAUDS

        if type(baud) is not int or baud not in UART_BAUDS:
            raise ValueError('invalid UART baud')
        reply, _ = self._command(f'BAUD {baud}')
        actual = reply.get('actual_baud')
        # ESP32's fractional divider reports 115201 for nominal 115200.
        allowed = (115200, 115201) if baud == 115200 else (baud,)
        if reply.get('requested_baud') != baud or type(actual) is not int or actual not in allowed:
            raise ValueError('UART baud readback mismatch')
        return actual

    def read(self, generation, offset, length):
        if any(type(v) is not int or v < 0 for v in (generation, offset, length)) or not 1 <= length <= 1024:
            raise ValueError('invalid recorder READ range')
        header, deadline = self._command(f'READ {generation} {offset} {length}')
        if (type(header.get('offset')) is not int or header['offset'] != offset or
                type(header.get('length')) is not int or header['length'] != length or
                not isinstance(header.get('crc32'), str) or
                not re.fullmatch('[0-9a-fA-F]{8}', header['crc32'])):
            raise ValueError('invalid recorder READ header')
        data = self._exact(length, deadline)
        if zlib.crc32(data) & 0xffffffff != int(header['crc32'], 16):
            raise ValueError('recorder chunk CRC mismatch')
        return data

    def dump(self, directory):
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')
        final = directory / ('record-' + stamp + '.bin')
        partial = Path(str(final) + '.part')
        sidecar = Path(str(final) + '.json')
        metadata = dict(complete=False, file=partial.name, bytes=0,
                        started_utc=datetime.now(timezone.utc).isoformat())
        digest = hashlib.sha256()
        try:
            with partial.open('xb') as output:
                self.info('STOP')
                before = self.info()
                metadata['recorder'] = before
                if not before['available'] or before['recording']:
                    raise ValueError('recorder is unavailable or not frozen')
                while metadata['bytes'] < before['retained_bytes']:
                    offset = metadata['bytes']
                    data = self.read(before['generation'], offset,
                                     min(1024, before['retained_bytes'] - offset))
                    output.write(data)
                    digest.update(data)
                    metadata['bytes'] += len(data)
                after = self.info()
                metadata['final_recorder'] = after
                if (after['recording'] or not after['available'] or
                        any(after[k] != before[k] for k in ('boot_id', 'generation', 'retained_bytes'))):
                    raise ValueError('recorder identity changed during dump')
            partial.replace(final)
            metadata.update(complete=True, file=final.name)
            return final
        except BaseException as error:
            metadata['error'] = type(error).__name__ + ': ' + str(error)
            raise
        finally:
            metadata.update(sha256=digest.hexdigest(), ended_utc=datetime.now(timezone.utc).isoformat())
            sidecar.write_text(json.dumps(metadata, indent=2), encoding='utf-8')
