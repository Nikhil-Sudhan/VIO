"""Real vio_stream binary: startup handshake must survive a slow sensor start.

Regression for 2026-12-08 runs 172454/174459 (first run after reboot failed
with 'Invalid/stale receipt timestamp' on IMU sequence 0)."""
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from live_bridge import LiveBridge,ROOT
from test_fifo_decode import slot,batch

CONFIG=ROOT/'calibration/downward-case-20261204/supervised-downward-v1/estimator_config.yaml'
BINARY=ROOT/'build/adapter/vio_stream'


@unittest.skipUnless(BINARY.exists() and CONFIG.exists(),'estimator binary/config not built')
class RealEstimatorStartup(unittest.TestCase):
    def run_with_sensor_delay(self,delay_s):
        stop=threading.Event();errors=[]
        with tempfile.TemporaryDirectory() as folder:
            bridge=LiveBridge(CONFIG,folder,stop,errors)
            self.assertIsNotNone(bridge.report['estimator_ready_s'])
            time.sleep(delay_s)  # sensors starting; estimator must wait, not time out
            base=time.clock_gettime_ns(time.CLOCK_BOOTTIME)
            for i in range(30):
                tick=100+i*24*192;host=base+tick*25520
                bridge.submit({'kind':'clock_anchor','sensor_ticks_u32':tick,'host_before_boot_ns':host-200_000,'host_after_boot_ns':host+200_000})
                r=batch(b''.join(slot(tick+j*192,j%4) for j in range(24)))
                r['host_after_boot_ns']=host+23*192*25520+2_000_000
                while time.clock_gettime_ns(time.CLOCK_BOOTTIME)<r['host_after_boot_ns']:time.sleep(.002)
                bridge.submit(r)
            result=bridge.close()
            log=(Path(folder)/'estimator.log').read_text(errors='replace')
        return result,errors,log

    def test_slow_sensor_start_is_not_stale(self):
        result,errors,log=self.run_with_sensor_delay(2.5)
        self.assertNotIn('stale',log)
        self.assertNotIn('stalled',log)
        self.assertGreater(result['imu_sent'],100)
        self.assertTrue(result['normal_end_sent'])
        # IMU-only input cannot initialize; reaching that check proves the whole
        # stream, including the delayed first packet, was accepted.
        self.assertIn('No initialized states',log)


if __name__=='__main__':unittest.main()
