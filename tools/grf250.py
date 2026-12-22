"""LightWare GRF-250 / GRF-500 acquisition over USB (or UART), LightWare binary "LWNX" protocol.

This is the VIO's only range finder (replaced the TFmini-S on 2026-12-22). Over USB it is a
CDC-ACM port; find_device() picks /dev/serial/by-id/usb-LightWare_* so ttyACM numbering cannot move it.

Protocol (from ArduPilot AP_LightWareSerial + AP_RangeFinder_LightWare_GRF*, master 2026-12;
the LightWare product guide could not be downloaded; check against it when the unit arrives):
  packet   0xAA | flags_lo flags_hi | msg_id | payload | crc_lo crc_hi
  flags    ((payload_len + 1) << 6) | write_bit      (the +1 counts msg_id)
  crc      CRC-16/XMODEM (poly 0x1021, init 0) over header..payload, little-endian
  startup  send b"UUU" to put the sensor in serial mode, then read PRODUCT_NAME (0) -> "GRF..."
  config   UPDATE_RATE (74) = Hz (u32), DISTANCE_OUTPUT (27) = bitmask (u32), STREAM (30) = 5
  data     DISTANCE_DATA_CM (44) payload: u32 distance, u32 strength_db
           The "cm" field is really 0.1 m steps: on GRF250 hw 3 / fw 1.3.1 (2026-12-22)
           DISTANCE_DATA_CM said 99 while DISTANCE_DATA_MM said 9900 mm -> DISTANCE_SCALE_CM = 10.
           Bit 6 adds a third u32, logged as temperature in 0.01 degC (read 38.6-40.1 on the
           bench; inferred, not from the manual). Payload fields follow ascending bit order.
Rows match tools/rangefinder.py (CSV_FIELDS), so record.py can write them to range.csv the same way.
Timestamps: host BOOTTIME at the read that completed the packet; `direct` as in rangefinder.py.

usage:  python3 tools/grf250.py [--device auto] [--seconds 5] [--rate 50]
        python3 tools/grf250.py --selftest        (no hardware: fake sensor on a pty)
"""
import glob
import os
import struct
import threading
import time
import traceback

HEADER = 0xAA
MSG = dict(PRODUCT_NAME=0, HARDWARE_VERSION=1, FIRMWARE_VERSION=2, SERIAL_NUMBER=3, DISTANCE_OUTPUT=27,
           STREAM=30, DISTANCE_DATA_CM=44, DISTANCE_DATA_MM=45, UPDATE_RATE=74, RETURN_MODE=77)
STREAM_CM_DISTANCES = 5
# distance-output bits: 0 first raw, 1 first filtered, 2 first strength, 3 last raw, 4 last filtered, 5 last strength,
# 6 temperature (inferred, 0.01 degC)
OUTPUT_FIRST_FILTERED = (1 << 1) | (1 << 2) | (1 << 6)   # payload: distance, strength, temperature
DISTANCE_SCALE_CM = 10          # bench-checked against DISTANCE_DATA_MM (see docstring)
MAX_CM = 25000
PAYLOAD_MAX = 256           # as ArduPilot; bounds the stall after a false header byte
CSV_FIELDS = ['sequence', 'host_receipt_boot_ns', 'transmit_start_boot_ns', 'direct', 'distance_cm',
              'strength', 'temperature_raw', 'temperature_c', 'valid', 'invalid_reason']


def find_device():
    """Stable path of the USB-attached LightWare sensor, or None."""
    found = sorted(glob.glob('/dev/serial/by-id/usb-LightWare_*'))
    return found[0] if found else None


def boot_ns():
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


def crc_xmodem(data, crc=0):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def encode(msg_id, payload=b'', write=False):
    flags = ((len(payload) + 1) << 6) | (1 if write else 0)
    body = bytes([HEADER, flags & 0xFF, flags >> 8, msg_id]) + bytes(payload)
    return body + struct.pack('<H', crc_xmodem(body))


class LWNXDecoder:
    """Resynchronizing packet decoder. Holds no hardware."""

    def __init__(self):
        self.buffer = bytearray()
        self.crc_failures = 0
        self.discarded_bytes = 0

    def push(self, data):
        """Returns [(msg_id, payload, end_of_chunk)]; end_of_chunk = packet ended on the chunk's last byte."""
        out = []
        self.buffer.extend(data)
        i = 0
        while True:
            while i < len(self.buffer) and self.buffer[i] != HEADER:
                i += 1
                self.discarded_bytes += 1
            if len(self.buffer) - i < 4:
                break
            n = ((self.buffer[i + 1] | self.buffer[i + 2] << 8) >> 6)  # msg_id + payload
            if n == 0 or n > PAYLOAD_MAX + 1:
                i += 1
                self.discarded_bytes += 1
                continue
            total = 3 + n + 2
            if len(self.buffer) - i < total:
                break
            pkt = bytes(self.buffer[i:i + total])
            if crc_xmodem(pkt[:-2]) != struct.unpack('<H', pkt[-2:])[0]:
                self.crc_failures += 1
                i += 1
                self.discarded_bytes += 1
                continue
            i += total
            out.append((pkt[3], pkt[4:-2], i == len(self.buffer)))
        del self.buffer[:i]
        return out


def classify(distance_cm, min_cm=20, max_cm=MAX_CM):
    if distance_cm <= 0:
        return 'no_return'
    if distance_cm < min_cm:
        return 'below_minimum'
    if distance_cm > max_cm:
        return 'above_maximum'
    return ''


class GRFReader:
    """Background UART reader with the same sink/stop/errors/report interface as RangeFinderReader."""

    def __init__(self, device, sink, stop, errors, baud=115200, rate_hz=50, open_serial=None):
        self.device, self.sink, self.stop, self.errors, self.baud = device, sink, stop, errors, baud
        self.rate_hz, self.open_serial = rate_hz, open_serial
        self.decoder = LWNXDecoder()
        self.product = None
        self.report = {'device': device, 'baud': baud, 'protocol': 'LightWare LWNX binary (GRF), DISTANCE_DATA_CM',
                       'distance_scale_cm': DISTANCE_SCALE_CM, 'rate_hz_requested': rate_hz, 'product': None,
                       'frames': 0, 'valid_frames': 0, 'direct_frames': 0, 'checksum_failures': 0,
                       'discarded_bytes': 0, 'read_stalls': 0, 'first_frame_boot_ns': None,
                       'last_frame_boot_ns': None, 'invalid_reasons': {},
                       'timestamp': 'host BOOTTIME at read completion of the packet'}
        self.ready = threading.Event()
        self.thread = threading.Thread(target=self.run, name='grf250', daemon=True)

    def start(self, timeout=5.0):
        self.thread.start()
        if not self.ready.wait(timeout):
            raise RuntimeError(f'No GRF distance packets on {self.device} within {timeout:.1f} s')
        if self.errors:
            raise RuntimeError('GRF failed to start')

    def _open(self):
        if self.open_serial:
            return self.open_serial()
        import serial
        return serial.Serial(self.device, self.baud, timeout=0.1)

    def _request(self, port, msg_id, payload=b'', write=False, want=None, tries=20):
        """Send, wait for the reply with the same id; returns its payload."""
        want = msg_id if want is None else want
        for _ in range(tries):
            if msg_id == MSG['PRODUCT_NAME']:
                port.write(b'UUU')
            port.write(encode(msg_id, payload, write))
            deadline = time.monotonic() + 0.15
            while time.monotonic() < deadline:
                data = port.read(max(1, port.in_waiting))
                for mid, pl, _ in self.decoder.push(data):
                    if mid == want:
                        return pl
        raise RuntimeError(f'GRF did not answer message {msg_id}')

    def configure(self, port):
        name = self._request(port, MSG['PRODUCT_NAME'])
        self.product = name.split(b'\0')[0].decode(errors='replace')
        if not self.product.startswith('GRF'):
            raise RuntimeError(f'Unexpected product name {self.product!r}')
        self.report['product'] = self.product
        got = self._request(port, MSG['UPDATE_RATE'], struct.pack('<I', self.rate_hz), write=True)
        if len(got) >= 4 and struct.unpack('<I', got[:4])[0] != self.rate_hz:
            raise RuntimeError(f'GRF update rate readback {struct.unpack("<I", got[:4])[0]} != {self.rate_hz}')
        self._request(port, MSG['DISTANCE_OUTPUT'], struct.pack('<I', OUTPUT_FIRST_FILTERED), write=True)
        self._request(port, MSG['STREAM'], struct.pack('<I', STREAM_CM_DISTANCES), write=True)

    def run(self):
        port = None
        sequence = 0
        last_progress = time.monotonic()
        try:
            port = self._open()
            port.reset_input_buffer()
            self.configure(port)
            while not self.stop.is_set():
                waiting = port.in_waiting
                data = port.read(max(1, waiting))
                receipt = boot_ns()
                if not data:
                    self.report['read_stalls'] += 1
                    if time.monotonic() - last_progress > 1.0:
                        raise RuntimeError('GRF delivered no bytes for one second')
                    continue
                last_progress = time.monotonic()
                blocked = waiting == 0
                if blocked:
                    # USB delivers a whole packet in one transfer: the blocking read returned its first
                    # byte, the rest is already buffered. Take it now so the packet still counts as
                    # directly observed (arrival = receipt) instead of as backlog.
                    data += port.read(port.in_waiting)
                for mid, pl, at_end in self.decoder.push(data):
                    if mid != MSG['DISTANCE_DATA_CM'] or len(pl) < 8:
                        continue
                    raw, strength = struct.unpack('<II', pl[:8])
                    temp_raw = struct.unpack('<i', pl[8:12])[0] if len(pl) >= 12 else 0
                    cm = raw * DISTANCE_SCALE_CM
                    reason = classify(cm)
                    tx = round((3 + 1 + len(pl) + 2) * 10 * 1e9 / self.baud)
                    row = {'sequence': sequence, 'host_receipt_boot_ns': receipt, 'transmit_start_boot_ns': receipt - tx,
                           'direct': bool(blocked and at_end), 'distance_cm': cm, 'strength': strength,
                           'temperature_raw': temp_raw, 'temperature_c': temp_raw / 100,
                           'valid': not reason, 'invalid_reason': reason}
                    sequence += 1
                    r = self.report
                    r['frames'] += 1
                    r['valid_frames'] += not reason
                    r['direct_frames'] += row['direct']
                    if reason:
                        r['invalid_reasons'][reason] = r['invalid_reasons'].get(reason, 0) + 1
                    r['first_frame_boot_ns'] = r['first_frame_boot_ns'] or receipt
                    r['last_frame_boot_ns'] = receipt
                    self.sink(row)
                    self.ready.set()
                self.report['checksum_failures'] = self.decoder.crc_failures
                self.report['discarded_bytes'] = self.decoder.discarded_bytes
        except Exception:
            self.errors.append(traceback.format_exc())
            self.stop.set()
        finally:
            if port is not None:
                try:
                    port.close()
                except Exception:
                    self.errors.append(traceback.format_exc())
            self.ready.set()

    def join(self, timeout=5):
        self.thread.join(timeout)
        if self.thread.is_alive():
            self.errors.append('GRF reader did not stop')
        r = self.report
        if r['first_frame_boot_ns'] and r['last_frame_boot_ns'] and r['frames'] > 1:
            r['mean_rate_hz'] = (r['frames'] - 1) / ((r['last_frame_boot_ns'] - r['first_frame_boot_ns']) / 1e9)
        return r


def fake_sensor(fd, stop, distance_raw=123, rate_hz=50):
    """Simulated GRF on a pty master: answers config, then streams DISTANCE_DATA_CM."""
    dec, streaming, rate = LWNXDecoder(), False, rate_hz
    os.set_blocking(fd, False)
    nxt = time.monotonic()
    while not stop.is_set():
        try:
            data = os.read(fd, 256)
        except BlockingIOError:
            data = b''
        for mid, pl, _ in dec.push(data.replace(b'UUU', b'')):
            if mid == MSG['PRODUCT_NAME']:
                os.write(fd, encode(mid, b'GRF250\0' + bytes(9)))
            elif mid == MSG['UPDATE_RATE']:
                rate = struct.unpack('<I', pl[:4])[0] if pl else rate
                os.write(fd, encode(mid, struct.pack('<I', rate)))
            elif mid in (MSG['DISTANCE_OUTPUT'], MSG['STREAM']):
                streaming |= mid == MSG['STREAM']
                os.write(fd, encode(mid, pl))
        if streaming and time.monotonic() >= nxt:
            os.write(fd, b'\x00\x13' + encode(MSG['DISTANCE_DATA_CM'], struct.pack('<IIi', distance_raw, 45, 3950)))
            nxt += 1 / rate
        time.sleep(0.002)


def selftest():
    import pty
    assert crc_xmodem(b'123456789') == 0x31C3, 'CRC-16/XMODEM check value'
    d = LWNXDecoder()
    pkt = encode(44, struct.pack('<II', 5000, 40))
    got = d.push(b'\x55\x00\x13' + pkt[:5]) + d.push(pkt[5:] + bytearray(pkt[:-1]) + b'\x00')
    assert [(m, p) for m, p, _ in got] == [(44, struct.pack('<II', 5000, 40))], got
    master, slave = pty.openpty()
    stop, errors, rows = threading.Event(), [], []
    sim = threading.Thread(target=fake_sensor, args=(master, stop), daemon=True)
    sim.start()
    import serial
    reader = GRFReader(os.ttyname(slave), rows.append, stop, errors,
                       open_serial=lambda: serial.Serial(os.ttyname(slave), 115200, timeout=0.1))
    reader.start()
    time.sleep(1.0)
    stop.set()
    rep = reader.join()
    assert not errors, errors
    assert rep['product'] == 'GRF250' and rows and all(r['distance_cm'] == 1230 and r['valid'] and r['temperature_c'] == 39.5
                                                       for r in rows), rows[:3]
    print(f"selftest OK: product {rep['product']}, {len(rows)} packets in ~1 s "
          f"({rep.get('mean_rate_hz', 0):.0f} Hz), distance {rows[-1]['distance_cm']} cm, "
          f"crc failures {rep['checksum_failures']}")
    return 0


def main():
    import argparse
    import json
    import statistics
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--device', default='auto', help='auto = /dev/serial/by-id/usb-LightWare_*')
    p.add_argument('--baud', type=int, default=115200)
    p.add_argument('--rate', type=int, default=50)
    p.add_argument('--seconds', type=float, default=5)
    p.add_argument('--selftest', action='store_true')
    a = p.parse_args()
    if a.selftest:
        return selftest()
    if a.device == 'auto':
        a.device = find_device() or p.error('no USB LightWare sensor found (/dev/serial/by-id/usb-LightWare_*)')
    stop, errors, rows = threading.Event(), [], []
    reader = GRFReader(a.device, rows.append, stop, errors, baud=a.baud, rate_hz=a.rate)
    reader.start()
    time.sleep(a.seconds)
    stop.set()
    report = reader.join()
    valid = [r['distance_cm'] for r in rows if r['valid']]
    report['distance_cm'] = {'median': statistics.median(valid), 'min': min(valid), 'max': max(valid)} if valid else None
    report['strength_median'] = statistics.median(r['strength'] for r in rows) if rows else None
    print(json.dumps(report, indent=2))
    if errors:
        print('\n'.join(errors))
    return int(bool(errors))


if __name__ == '__main__':
    raise SystemExit(main())
