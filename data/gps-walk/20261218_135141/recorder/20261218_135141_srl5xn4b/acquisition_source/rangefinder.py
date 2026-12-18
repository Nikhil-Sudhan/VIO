"""Benewake TFmini-S / TFmini Plus UART acquisition (standard 9-byte output).

Frame: 0x59 0x59 Dist_L Dist_H Strength_L Strength_H Temp_L Temp_H Checksum.
Distance is centimetres in the default output unit. The device has no hardware
timestamp, so each frame carries the host BOOTTIME at which the read returning its
last byte completed. ``direct`` frames were completed by a read that had to wait
for that last byte, so their receipt time follows actual arrival. ``backlog``
frames were already buffered when read; their arrival time is only bounded above
by receipt and the estimator ignores them. ``transmit_start_boot_ns`` subtracts
the nominal 9-byte serial transmission time only. Internal ranging latency is
not measured here and is applied separately by the estimator configuration.
"""
import threading
import time
import traceback

FRAME = 9
HEADER = 0x59
INVALID_DISTANCES_CM = {0, 65535, 65534, 65532}  # TFmini-S 0 / TFmini Plus -1,-2,-4


def boot_ns():
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


def transmit_ns(baud):
    return round(FRAME * 10 * 1e9 / baud)  # 8N1: ten bit times per byte


def classify(distance_cm, strength, min_cm=10, max_cm=1200):
    """Return '' for a plausible distance, otherwise the reason it is unusable."""
    if distance_cm in INVALID_DISTANCES_CM:
        return 'device_invalid_code'
    if strength < 100:
        return 'weak_signal'
    if strength >= 65535:
        return 'overexposed'
    if distance_cm < min_cm:
        return 'below_minimum'
    if distance_cm > max_cm:
        return 'above_maximum'
    return ''


class TFminiDecoder:
    """Resynchronizing stream decoder. Holds no hardware."""

    def __init__(self):
        self.buffer = bytearray()
        self.checksum_failures = 0
        self.discarded_bytes = 0

    def bytes_to_complete(self):
        """Bytes needed to finish the frame being assembled (at least one)."""
        if len(self.buffer) >= 2 and self.buffer[0] == HEADER and self.buffer[1] == HEADER:
            return max(1, FRAME - len(self.buffer))
        if len(self.buffer) == 1 and self.buffer[0] == HEADER:
            return FRAME - 1
        return FRAME

    def push(self, data, receipt_ns, direct):
        """Decode bytes; ``direct`` describes only the chunk's final byte."""
        frames = []
        start = len(self.buffer)
        self.buffer.extend(data)
        end_of_chunk = len(self.buffer)
        i = 0
        while len(self.buffer) - i >= 2:
            if self.buffer[i] != HEADER or self.buffer[i + 1] != HEADER:
                i += 1
                self.discarded_bytes += 1
                continue
            if len(self.buffer) - i < FRAME:
                break
            raw = bytes(self.buffer[i:i + FRAME])
            if sum(raw[:8]) & 0xFF != raw[8]:
                self.checksum_failures += 1
                i += 1
                self.discarded_bytes += 1
                continue
            frame_end = i + FRAME
            frames.append({
                'distance_cm': raw[2] | raw[3] << 8,
                'strength': raw[4] | raw[5] << 8,
                'temperature_raw': raw[6] | raw[7] << 8,
                'host_receipt_boot_ns': receipt_ns,
                'direct': bool(direct and frame_end == end_of_chunk and frame_end > start),
            })
            i = frame_end
        if i and len(self.buffer) - i == 1 and self.buffer[-1] != HEADER:
            i += 1
            self.discarded_bytes += 1
        del self.buffer[:i]
        return frames


class RangeFinderReader:
    """Background UART reader. Every decoded frame goes to ``sink(row)``."""

    def __init__(self, device, sink, stop, errors, baud=115200, open_serial=None):
        self.device, self.sink, self.stop, self.errors, self.baud = device, sink, stop, errors, baud
        self.decoder = TFminiDecoder()
        self.tx_ns = transmit_ns(baud)
        self.open_serial = open_serial
        self.report = {'device': device, 'baud': baud, 'protocol': 'Benewake 9-byte standard output, centimetres',
                       'frames': 0, 'valid_frames': 0, 'direct_frames': 0, 'checksum_failures': 0,
                       'discarded_bytes': 0, 'read_stalls': 0, 'first_frame_boot_ns': None,
                       'last_frame_boot_ns': None, 'invalid_reasons': {},
                       'timestamp': 'host BOOTTIME at read completion; transmit_start subtracts nominal 9-byte UART time only'}
        self.ready = threading.Event()
        self.thread = threading.Thread(target=self.run, name='rangefinder', daemon=True)

    def start(self, timeout=2.0):
        self.thread.start()
        if not self.ready.wait(timeout):
            raise RuntimeError(f'No valid-checksum range finder frames on {self.device} within {timeout:.1f} s')
        if self.errors:
            raise RuntimeError('Range finder failed to start')

    def _open(self):
        if self.open_serial:
            return self.open_serial()
        import serial
        return serial.Serial(self.device, self.baud, timeout=0.2)

    def run(self):
        port = None
        sequence = 0
        last_progress = time.monotonic()
        try:
            port = self._open()
            port.reset_input_buffer()
            while not self.stop.is_set():
                need = self.decoder.bytes_to_complete()
                waiting = port.in_waiting
                size = need if waiting < need else waiting
                data = port.read(size)
                receipt = boot_ns()
                if not data:
                    self.report['read_stalls'] += 1
                    if time.monotonic() - last_progress > 1.0:
                        raise RuntimeError('Range finder delivered no bytes for one second')
                    continue
                last_progress = time.monotonic()
                # Only a read that blocked for its final byte gives arrival time.
                direct = waiting < need and len(data) == size
                for frame in self.decoder.push(data, receipt, direct):
                    reason = classify(frame['distance_cm'], frame['strength'])
                    frame.update(sequence=sequence, transmit_start_boot_ns=receipt - self.tx_ns,
                                 temperature_c=frame['temperature_raw'] / 8 - 256,
                                 valid=not reason, invalid_reason=reason)
                    sequence += 1
                    r = self.report
                    r['frames'] += 1
                    r['valid_frames'] += not reason
                    r['direct_frames'] += frame['direct']
                    if reason:
                        r['invalid_reasons'][reason] = r['invalid_reasons'].get(reason, 0) + 1
                    r['first_frame_boot_ns'] = r['first_frame_boot_ns'] or receipt
                    r['last_frame_boot_ns'] = receipt
                    self.sink(frame)
                    self.ready.set()
                self.report['checksum_failures'] = self.decoder.checksum_failures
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
            self.errors.append('Range finder reader did not stop')
        r = self.report
        if r['first_frame_boot_ns'] and r['last_frame_boot_ns'] and r['frames'] > 1:
            r['mean_rate_hz'] = (r['frames'] - 1) / ((r['last_frame_boot_ns'] - r['first_frame_boot_ns']) / 1e9)
        return r


CSV_FIELDS = ['sequence', 'host_receipt_boot_ns', 'transmit_start_boot_ns', 'direct', 'distance_cm',
              'strength', 'temperature_raw', 'temperature_c', 'valid', 'invalid_reason']


def main():
    """Short standalone check: print rate and distance statistics."""
    import argparse
    import statistics
    p = argparse.ArgumentParser(description='Read a TFmini-S/Plus briefly and summarize; nothing is sent to the device.')
    p.add_argument('--device', default='/dev/ttyAMA0')
    p.add_argument('--seconds', type=float, default=3)
    a = p.parse_args()
    stop, errors, rows = threading.Event(), [], []
    reader = RangeFinderReader(a.device, rows.append, stop, errors)
    reader.start()
    time.sleep(a.seconds)
    stop.set()
    report = reader.join()
    valid = [r['distance_cm'] for r in rows if r['valid']]
    report['distance_cm'] = {'median': statistics.median(valid), 'min': min(valid), 'max': max(valid)} if valid else None
    report['strength_median'] = statistics.median(r['strength'] for r in rows) if rows else None
    report['temperature_c_last'] = rows[-1]['temperature_c'] if rows else None
    import json
    print(json.dumps(report, indent=2))
    if errors:
        print('\n'.join(errors))
    return int(bool(errors))


if __name__ == '__main__':
    raise SystemExit(main())
