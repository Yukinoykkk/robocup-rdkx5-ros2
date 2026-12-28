import math
import unittest

from carbot_vision.steering_control import SteeringConfig, SteeringController
from carbot_vision.stm32_protocol import DiagnosticParser, steering_frame


class SteeringTests(unittest.TestCase):
    def run_error(self, error):
        c = SteeringController()
        previous = c.command
        for i in range(151):
            now = i * .02
            if i % 3 == 0:
                c.observe(error, True, now)
            command = c.step(now)
            self.assertLessEqual(abs(c.command - previous), 1.200001)
            self.assertTrue(60 <= command <= 105)
            previous = c.command
        return c

    def test_direction_center_and_saturation(self):
        self.assertGreater(self.run_error(50).command, 80)
        self.assertLess(self.run_error(-50).command, 80)
        self.assertEqual(self.run_error(0).command, 80)
        self.assertEqual(self.run_error(10000).command, 105)
        self.assertEqual(self.run_error(-10000).command, 60)

    def test_deadband(self):
        for error in (-2, -1, 0, 1, 2):
            self.assertEqual(self.run_error(error).command, 80)

    def test_hold_without_new_results_and_with_held_frames(self):
        c = self.run_error(1000)
        target = c.target
        for i in range(1, 501):
            c.step(3 + i * .02)
        self.assertEqual(c.target, target)
        self.assertEqual(c.command, 105)
        for i in range(1, 101):
            now = 13 + i * .02
            c.observe(1000, True, now, held=True)
            c.step(now)
        self.assertEqual(c.command, 105)
        self.assertEqual(c.state, 'HOLD')

    def test_loss_recovery_and_no_derivative_kick(self):
        c = self.run_error(1000)
        c.observe(0, False, 3.02)
        self.assertEqual(c.target, 105)
        for i in range(1, 101):
            c.step(3 + i * .02)
        c.observe(-30, True, 5.02)
        self.assertEqual(c.derivative, 0)
        self.assertLess(c.target, 80)
        target = c.target
        for bad in (float('nan'), float('inf')):
            c.observe(bad, True, 5.04)
            self.assertEqual(c.target, target)
            self.assertTrue(math.isfinite(c.step(5.04)))

    def test_slow_valid_results_update_target(self):
        c = self.run_error(100)
        c.observe(-100, True, 30)
        self.assertLess(c.target, 80)
        for i in range(101):
            c.step(30 + i * .02)
        self.assertLess(c.command, 80)

    def test_startup_without_valid_result_stays_centered(self):
        c = SteeringController()
        c.observe(100, False, 0)
        c.observe(100, True, 1, held=True)
        self.assertEqual(c.step(10), 80)

    def test_stall_does_not_jump_output(self):
        c = SteeringController()
        c.step(0)
        c.observe(10000, True, 10)
        c.step(10)
        self.assertLessEqual(c.command - 80, 6)

    def test_parameter_validation_and_reset(self):
        for kwargs in ({'center': 90}, {'left': 50}, {'right': 110},
                       {'slew_rate': 0}, {'kp': float('nan')}, {'kd': -1}):
            with self.assertRaises(ValueError):
                SteeringConfig(**kwargs)
        c = self.run_error(100)
        c.configure(SteeringConfig(kp=.4))
        self.assertEqual(c.target, 80)
        self.assertIsNone(c.last_sample)


class ProtocolTests(unittest.TestCase):
    @staticmethod
    def diagnostic():
        frame = bytearray(b'\xa5\x5a\x00\x33\x50\x50\x06\xbb' + b'\x00\x00' * 4)
        checksum = 0
        for byte in frame:
            checksum ^= byte
        return bytes(frame + bytes((checksum, 0x7d)))

    def test_zero_speed_and_bounds(self):
        for command in range(-10, 200):
            frame = steering_frame(command)
            self.assertEqual(len(frame), 8)
            self.assertEqual(frame[:2], b'\0\0')
            self.assertEqual(frame[3:6], b'\xa5\x5a\x01')
            self.assertEqual(frame[7], 0x7d)
            self.assertTrue(60 <= frame[2] <= 105)

    def test_all_split_positions(self):
        frame = self.diagnostic()
        for split in range(1, 18):
            p = DiagnosticParser()
            self.assertEqual(p.feed(b'noise' + frame[:split]), [])
            result = p.feed(frame[split:])
            self.assertEqual(len(result), 1)
            self.assertEqual(result[0]['servo_pwm'], 1723)

    def test_corrupt_and_concatenated(self):
        frame = self.diagnostic()
        bad = bytearray(frame)
        bad[16] ^= 1
        p = DiagnosticParser()
        self.assertEqual(len(p.feed(bad + frame + frame)), 2)


if __name__ == '__main__':
    unittest.main()
