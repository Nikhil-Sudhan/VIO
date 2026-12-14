"""TFmini-S/Plus decoding, timestamp quality, validity and transport packing."""
import csv
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from rangefinder import TFminiDecoder, RangeFinderReader, classify, transmit_ns
from stream_protocol import HEADER, RANGE, MAGIC_RANGE, range_packet


def frame(distance, strength=1000, temp=2448):
    body = bytes([0x59, 0x59]) + struct.pack('<HHH', distance, strength, temp)
    return body + bytes([sum(body) & 0xFF])


class DecoderTests(unittest.TestCase):
    def test_single_frame_direct(self):
        d = TFminiDecoder()
        out = d.push(frame(147), 1000, True)
        self.assertEqual(len(out), 1)
        self.assertEqual((out[0]['distance_cm'], out[0]['strength']), (147, 1000))
        self.assertTrue(out[0]['direct'])

    def test_backlog_only_last_frame_direct(self):
        d = TFminiDecoder()
        out = d.push(frame(100) + frame(101) + frame(102), 5, True)
        self.assertEqual([f['direct'] for f in out], [False, False, True])
        out = d.push(frame(100) + frame(101), 6, False)
        self.assertEqual([f['direct'] for f in out], [False, False])

    def test_split_frame_and_resync(self):
        d = TFminiDecoder()
        data = b'\x00\x13\x59' + frame(250)
        self.assertEqual(d.push(data[:7], 1, True), [])
        out = d.push(data[7:], 2, True)
        self.assertEqual([f['distance_cm'] for f in out], [250])
        self.assertEqual(out[0]['host_receipt_boot_ns'], 2)
        self.assertGreaterEqual(d.discarded_bytes, 2)

    def test_checksum_failure_rejected(self):
        d = TFminiDecoder()
        bad = bytearray(frame(300)); bad[8] ^= 0xFF
        out = d.push(bytes(bad) + frame(301), 3, True)
        self.assertEqual([f['distance_cm'] for f in out], [301])
        self.assertEqual(d.checksum_failures, 1)

    def test_bytes_to_complete(self):
        d = TFminiDecoder()
        self.assertEqual(d.bytes_to_complete(), 9)
        d.push(frame(10)[:4], 1, True)
        self.assertEqual(d.bytes_to_complete(), 5)

    def test_validity(self):
        self.assertEqual(classify(150, 1000), '')
        self.assertEqual(classify(3, 4600), 'below_minimum')
        self.assertEqual(classify(150, 50), 'weak_signal')
        self.assertEqual(classify(150, 65535), 'overexposed')
        self.assertEqual(classify(65535, 1000), 'device_invalid_code')
        self.assertEqual(classify(0, 1000), 'device_invalid_code')
        self.assertEqual(classify(1300, 1000), 'above_maximum')

    def test_transmit_time(self):
        self.assertEqual(transmit_ns(115200), 781250)


class FakeSerial:
    """Delivers frames at 100 Hz like the device; never sent any bytes."""
    def __init__(self, frames):
        self.data = bytearray(b''.join(frames)); self.start = time.monotonic(); self.taken = 0
        self.written = b''

    def _available(self):
        due = int((time.monotonic() - self.start) / 0.01) * 9 + 9
        return max(0, min(len(self.data), due) - self.taken)

    @property
    def in_waiting(self):
        return self._available()

    def read(self, size):
        deadline = time.monotonic() + 0.2
        while self._available() < size and time.monotonic() < deadline:
            time.sleep(0.0005)
        n = min(size, self._available())
        chunk = bytes(self.data[self.taken:self.taken + n]); self.taken += n
        return chunk

    def reset_input_buffer(self): pass
    def write(self, data): self.written += data
    def close(self): pass


class ReaderTests(unittest.TestCase):
    def test_reader_rows_and_report(self):
        fake = FakeSerial([frame(120 + i % 3) for i in range(30)])
        rows, errors, stop = [], [], threading.Event()
        reader = RangeFinderReader('fake', rows.append, stop, errors, open_serial=lambda: fake)
        reader.start()
        time.sleep(0.25); stop.set()
        report = reader.join()
        self.assertFalse(fake.written, 'reader must never command the device')
        self.assertGreaterEqual(len(rows), 15)
        self.assertEqual([r['sequence'] for r in rows], list(range(len(rows))))
        self.assertTrue(all(r['valid'] and r['temperature_c'] == 50.0 for r in rows))
        self.assertGreater(report['direct_frames'], len(rows) // 2)
        direct = [r['host_receipt_boot_ns'] for r in rows if r['direct']]
        self.assertEqual(direct, sorted(set(direct)))
        self.assertEqual(rows[0]['transmit_start_boot_ns'], rows[0]['host_receipt_boot_ns'] - 781250)


class PacketTests(unittest.TestCase):
    def test_range_packet_layout(self):
        packet = range_packet(10, 11, 7, 1.47, 1000, 50.0, True)
        kind, ts, receipt, seq, length = HEADER.unpack(packet[:HEADER.size])
        self.assertEqual((kind, ts, receipt, seq, length), (4, 10, 11, 7, 32))
        self.assertEqual(RANGE.unpack(packet[HEADER.size:]), (1.47, 1000.0, 50.0, 1.0))
        self.assertEqual(MAGIC_RANGE, b'PIVIO002')
        with self.assertRaises(ValueError):
            range_packet(1, 1, 1, float('nan'), 1, 1, True)


class ReplayExportTests(unittest.TestCase):
    def test_export_keeps_only_direct(self):
        """Mirror of prepare_hardware_replay's range filter on a small file."""
        from rangefinder import CSV_FIELDS
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'range.csv'
            with path.open('w', newline='') as f:
                w = csv.DictWriter(f, fieldnames=CSV_FIELDS); w.writeheader()
                for i, direct in enumerate([True, False, True]):
                    w.writerow(dict(sequence=i, host_receipt_boot_ns=100 + i, transmit_start_boot_ns=90 + i * 10,
                                    direct=direct, distance_cm=150, strength=900, temperature_raw=2448,
                                    temperature_c=50.0, valid=True, invalid_reason=''))
            rows = [r for r in csv.DictReader(path.open()) if r['direct'] == 'True']
            self.assertEqual([r['sequence'] for r in rows], ['0', '2'])


if __name__ == '__main__':
    unittest.main()
