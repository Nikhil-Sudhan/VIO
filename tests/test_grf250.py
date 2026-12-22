"""LightWare GRF-250 (LWNX) decoding, USB timing, validity, transport packing and replay export."""
import csv
import os
import pty
import struct
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from grf250 import CSV_FIELDS, GRFReader, LWNXDecoder, classify, crc_xmodem, encode, fake_sensor  # noqa: E402
from stream_protocol import HEADER, RANGE, MAGIC_RANGE, range_packet  # noqa: E402


def distance_packet(raw, strength=70, temp=4000):
    return encode(44, struct.pack('<IIi', raw, strength, temp))


class DecoderTests(unittest.TestCase):
    def test_crc_check_value(self):
        self.assertEqual(crc_xmodem(b'123456789'), 0x31C3)

    def test_real_device_reply_decodes(self):
        # Captured from GRF250 hw3 fw1.3.1 (2026-12-22): DISTANCE_DATA_CM, output bits 0,2,6.
        payload = bytes.fromhex('6300000053000000180f0000')
        out = LWNXDecoder().push(encode(44, payload))
        self.assertEqual(struct.unpack('<IIi', out[0][1]), (99, 83, 3864))

    def test_split_packet_and_resync(self):
        d = LWNXDecoder()
        pkt = distance_packet(500)
        self.assertEqual(d.push(b'\x00\x13' + pkt[:6]), [])
        out = d.push(pkt[6:])
        self.assertEqual([(m, struct.unpack('<I', p[:4])[0], end) for m, p, end in out], [(44, 500, True)])
        self.assertGreaterEqual(d.discarded_bytes, 2)

    def test_crc_failure_rejected(self):
        d = LWNXDecoder()
        bad = bytearray(distance_packet(300)); bad[-1] ^= 0xFF
        out = d.push(bytes(bad) + distance_packet(301))
        self.assertEqual([struct.unpack('<I', p[:4])[0] for _, p, _ in out], [301])
        self.assertGreaterEqual(d.crc_failures, 1)

    def test_backlog_only_last_packet_at_end(self):
        out = LWNXDecoder().push(distance_packet(1) + distance_packet(2))
        self.assertEqual([end for _, _, end in out], [False, True])

    def test_validity(self):
        self.assertEqual(classify(990), '')
        self.assertEqual(classify(0), 'no_return')
        self.assertEqual(classify(10), 'below_minimum')
        self.assertEqual(classify(30000), 'above_maximum')


class ReaderTests(unittest.TestCase):
    def test_reader_on_fake_sensor(self):
        import serial
        master, slave = pty.openpty()
        stop, errors, rows = threading.Event(), [], []
        threading.Thread(target=fake_sensor, args=(master, stop), daemon=True).start()
        name = os.ttyname(slave)
        reader = GRFReader(name, rows.append, stop, errors,
                           open_serial=lambda: serial.Serial(name, 115200, timeout=0.1))
        reader.start()
        time.sleep(0.5); stop.set()
        report = reader.join()
        self.assertFalse(errors, errors)
        self.assertEqual(report['product'], 'GRF250')
        self.assertGreaterEqual(len(rows), 15)
        self.assertEqual([r['sequence'] for r in rows], list(range(len(rows))))
        self.assertTrue(all(r['valid'] and r['distance_cm'] == 1230 and r['temperature_c'] == 39.5 for r in rows))
        # Every row must carry finite numbers the live stream can pack.
        for r in rows:
            range_packet(r['transmit_start_boot_ns'], r['host_receipt_boot_ns'], r['sequence'],
                         r['distance_cm'] / 100, r['strength'], r['temperature_c'], r['direct'])
        self.assertGreater(report['direct_frames'], len(rows) // 2)
        direct = [r['host_receipt_boot_ns'] for r in rows if r['direct']]
        self.assertEqual(direct, sorted(set(direct)))


class PacketTests(unittest.TestCase):
    def test_range_packet_layout(self):
        packet = range_packet(10, 11, 7, 9.9, 70, 40.1, True)
        kind, ts, receipt, seq, length = HEADER.unpack(packet[:HEADER.size])
        self.assertEqual((kind, ts, receipt, seq, length), (4, 10, 11, 7, 32))
        self.assertEqual(RANGE.unpack(packet[HEADER.size:]), (9.9, 70.0, 40.1, 1.0))
        self.assertEqual(MAGIC_RANGE, b'PIVIO002')
        with self.assertRaises(ValueError):
            range_packet(1, 1, 1, float('nan'), 1, 1, True)


class ReplayExportTests(unittest.TestCase):
    def test_export_keeps_only_direct(self):
        """Mirror of prepare_hardware_replay's range filter on a small file."""
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'range.csv'
            with path.open('w', newline='') as f:
                w = csv.DictWriter(f, fieldnames=CSV_FIELDS); w.writeheader()
                for i, direct in enumerate([True, False, True]):
                    w.writerow(dict(sequence=i, host_receipt_boot_ns=100 + i, transmit_start_boot_ns=90 + i * 10,
                                    direct=direct, distance_cm=990, strength=70, temperature_raw=4010,
                                    temperature_c=40.1, valid=True, invalid_reason=''))
            rows = [r for r in csv.DictReader(path.open()) if r['direct'] == 'True']
            self.assertEqual([r['sequence'] for r in rows], ['0', '2'])
            self.assertEqual(float(rows[0]['temperature_c']), 40.1)


if __name__ == '__main__':
    unittest.main()
