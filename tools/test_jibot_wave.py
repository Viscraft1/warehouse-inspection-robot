import importlib.util
import hashlib
from pathlib import Path
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('jibot_wave', Path(__file__).with_name('jibot_wave.py'))
wave = importlib.util.module_from_spec(spec)
spec.loader.exec_module(wave)


class FakeArm:
    def __init__(self, acknowledge=True):
        self.payloads, self.received, self.acknowledge = [], [], acknowledge
    def write(self, data):
        self.payloads.append(data)
        if data == wave.STOP and self.acknowledge:
            self.received.append(wave.STOP_ACK)
        return len(data)
    def flush(self): pass
    def reset_input_buffer(self): self.received.clear()
    def read_until(self, _ending):
        return self.received.pop(0) if self.received else b''


class JibotWaveTests(unittest.TestCase):
    def test_firmware_bytes_match_compiled_image(self):
        firmware = Path(__file__).with_name('firmware')/'Jibot1-32-stop-ack.hex'
        self.assertEqual(hashlib.sha256(firmware.read_bytes()).hexdigest(),
            'cc7c60e9a51a479ba59f7152613c19cbcb5fe1e07d87bc8f79a585d1c47c9cfd')

    def test_one_cycle_is_right_then_up_down_and_always_stops(self):
        arm, sleeps = FakeArm(), []
        self.assertEqual(wave.run(arm, cycles=1, sleep=sleeps.append), 1)
        self.assertEqual(arm.payloads, [wave.STOP, b'#000P1100T1800!',
            b'#001P1750T1000!', b'#001P1250T1000!', wave.STOP])
        self.assertEqual(sleeps, [1.9, 1., 1.])

    def test_exception_still_stops(self):
        arm = FakeArm()
        with self.assertRaises(RuntimeError):
            wave.run(arm, sleep=lambda _seconds: (_ for _ in ()).throw(RuntimeError('test')))
        self.assertEqual(arm.payloads[-1], wave.STOP)

    def test_old_firmware_never_receives_motion(self):
        arm = FakeArm(acknowledge=False)
        with patch.object(wave.time, 'monotonic', side_effect=[0, .1, 2, 3, 3.1, 5]):
            with self.assertRaisesRegex(RuntimeError, 'No verified stop ACK'):
                wave.run(arm, cycles=1)
        self.assertEqual(arm.payloads, [wave.STOP, wave.STOP])

    def test_stale_ack_does_not_unlock_motion(self):
        arm = FakeArm(acknowledge=False)
        arm.received.append(wave.STOP_ACK)
        with patch.object(wave.time, 'monotonic', side_effect=[0, .1, 2]):
            with self.assertRaisesRegex(RuntimeError, 'No verified stop ACK'):
                wave.stop(arm)
        self.assertEqual(arm.payloads, [wave.STOP])

    def test_shutdown_ack_failure_is_reported(self):
        arm = FakeArm()
        def disconnect(_seconds): arm.acknowledge = False
        with patch.object(wave.time, 'monotonic', side_effect=[0, .1, 3, 3.1, 5]):
            with self.assertRaisesRegex(RuntimeError, 'No verified stop ACK'):
                wave.run(arm, cycles=1, sleep=disconnect)
        self.assertEqual(arm.payloads[-1], wave.STOP)

    def test_bounds_and_usb_only_selection(self):
        for args in [(-1, 1500, 1000), (0, 899, 1000), (1, 2101, 1000), (1, 1500, 499)]:
            with self.assertRaises(ValueError): wave.command(*args)
        with patch.object(wave, 'usb_ports', return_value=['/dev/ttyUSB0']):
            self.assertEqual(wave.select_port('auto'), '/dev/ttyUSB0')
            with self.assertRaises(RuntimeError): wave.select_port('/dev/ttyS1')
        with patch.object(wave, 'usb_ports', return_value=['/dev/ttyUSB0', '/dev/ttyUSB1']):
            with self.assertRaises(RuntimeError): wave.select_port('auto')


if __name__ == '__main__': unittest.main()
