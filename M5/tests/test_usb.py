from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'host'))
from m5debug.cli import open_usb


class USBTests(unittest.TestCase):
    def test_modem_lines_deasserted_before_open(self):
        events = []

        class Port:
            def __init__(self, **kwargs):
                self.assertions = kwargs
                events.append(('construct', kwargs))

            def __setattr__(self, name, value):
                events.append((name, value))
                object.__setattr__(self, name, value)

            def open(self):
                events.append(('open', self.port, self.dtr, self.rts))

            def close(self):
                events.append(('close',))

        class SerialModule:
            Serial = Port

        port = open_usb(SerialModule, 'COM7')
        self.assertIsNone(port.assertions['port'])
        opening = events.index(('open', 'COM7', False, False))
        self.assertLess(events.index(('dtr', False)), opening)
        self.assertLess(events.index(('rts', False)), opening)
        self.assertLess(events.index(('port', 'COM7')), opening)
        self.assertNotIn(('close',), events)


if __name__ == '__main__':
    unittest.main()
