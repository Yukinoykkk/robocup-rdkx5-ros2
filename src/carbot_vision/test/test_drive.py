"""Single rear-drive protocol and actual sender lifecycle without Linux/ROS."""
import ast
from pathlib import Path
from types import SimpleNamespace as NS
import unittest

from carbot_vision.stm32_protocol import DiagnosticParser, steering_frame, request_crc
from carbot_vision.steering_control import SteeringController


class SenderHarness:
    """Execute actual node methods with a fake clock/UART, real parser/controller."""
    def __init__(self):
        path = Path(__file__).resolve().parents[1] / 'carbot_vision/visual_steering_node.py'
        cls = next(n for n in ast.parse(path.read_text(encoding='utf-8')).body
                   if isinstance(n, ast.ClassDef))
        cls.bases = [ast.Name(id='Node', ctx=ast.Load())]
        cls.body = [n for n in cls.body if isinstance(n, ast.FunctionDef)
                    and n.name != '__init__']
        self.now = 0.0
        self.rx = []
        self.writes = []
        self.fail_write = False
        self.logs = []
        logger = NS(info=self.logs.append, error=self.logs.append)
        base = type('Node', (), {'destroy_node': lambda _: None,
                                 'get_logger': lambda _: logger})
        namespace = dict(Node=base, time=NS(monotonic=lambda: self.now),
                         select=NS(select=lambda *args: ([1] if self.rx else [], [], [])),
                         os=NS(read=lambda *args: self.rx.pop(0), write=self.write,
                               close=lambda fd: None, open=lambda *args: 1,
                               O_RDWR=2, O_NOCTTY=256, O_NONBLOCK=2048),
                         termios=NS(error=OSError, B115200=115200, TIOCEXCL=1,
                                    CLOCAL=1, CREAD=2, CS8=4, VMIN=0, VTIME=1,
                                    TCSANOW=0, TCIOFLUSH=2,
                                    tcgetattr=lambda fd: [0, 0, 0, 0, 0, 0, [0, 0]],
                                    tcsetattr=lambda *args: None, tcflush=lambda *args: None),
                         fcntl=NS(flock=lambda *args: None, ioctl=lambda *args: None,
                                  LOCK_EX=1, LOCK_NB=2),
                         steering_frame=steering_frame, RDK_DRIVE_SPEED_MM_S=100,
                         DiagnosticParser=DiagnosticParser)
        tree = ast.fix_missing_locations(ast.Module(body=[cls], type_ignores=[]))
        exec(compile(tree, str(path), 'exec'), namespace)
        self.node = namespace['VisualSteeringNode'].__new__(namespace['VisualSteeringNode'])
        self.node.__dict__.update(
            fd=None, device='/dev/test', baud=115200, last_open=-float('inf'),
            last_log=float('inf'), parser=DiagnosticParser(), status=None,
            status_time=None, sent_command=80, sent_speed=0, camera_ready=False,
            stm32_ready=False, last_handshake=None, controller=SteeringController())

    def write(self, fd, frame):
        if self.fail_write:
            raise OSError('disconnected')
        self.writes.append(frame)
        return len(frame)

    @staticmethod
    def diagnostic():
        frame = bytearray.fromhex('a5 5a 00 01 50 50 06 bb 00 64 ff 9c 00 00 00 00')
        checksum = 0
        for value in frame:
            checksum ^= value
        return bytes(frame) + bytes((checksum, 0x7d))

    def tick(self, now, data=None):
        self.now = now
        if data is not None:
            self.rx.append(data)
        self.node.tick()

    def feedback(self, now):
        self.tick(now, self.diagnostic())

    def commands(self):
        return [(frame[0], frame[2]) for frame in self.writes]


class DriveTests(unittest.TestCase):
    def test_speed_range_and_servo_independence(self):
        for speed in (0, 1, 100, 255):
            for angle in (60, 80, 105):
                frame = steering_frame(angle, speed)
                self.assertEqual(frame[:6], bytes((speed, 0, angle, 0xa5, 0x5a, 1)))
                self.assertEqual(frame[6:], bytes((request_crc(frame[:6]), 0x7d)))
        for speed in (-1, 256, 1.5, True, float('nan')):
            with self.assertRaises(ValueError):
                steering_frame(80, speed)

    def test_crc_known_vector(self):
        self.assertEqual(request_crc(b'123456789'), 0xf4)

    def test_signed_drive_feedback_all_fragment_boundaries(self):
        frame = bytearray.fromhex('a5 5a 00 01 50 50 06 bb 00 64 ff 9c 00 00 00 00')
        check = 0
        for value in frame:
            check ^= value
        frame.extend((check, 0x7d))
        for split in range(1, 18):
            parser = DiagnosticParser()
            self.assertEqual(parser.feed(frame[:split]), [])
            status, = parser.feed(frame[split:])
            self.assertEqual(status['drive_target'], 100)
            self.assertEqual(status['drive_actual'], -100)

    def test_handshake_retries_then_waits_for_camera(self):
        h = SenderHarness()
        h.tick(0)
        h.tick(.1)
        self.assertEqual(h.commands(), [(0, 80)])
        h.tick(.2)
        self.assertEqual(h.commands(), [(0, 80), (0, 80)])
        h.feedback(.3)
        self.assertTrue(h.node.stm32_ready)
        self.assertEqual(h.commands()[-1], (0, 80))
        h.tick(10)
        self.assertEqual(len(h.writes), 3)  # no timed commands after handshake

    def test_first_image_allows_drive_without_any_valid_lane(self):
        h = SenderHarness()
        h.tick(0)
        h.feedback(.1)
        h.node.on_image(NS(data=b''))
        h.feedback(.2)
        self.assertEqual(h.commands()[-1], (0, 80))
        h.node.on_image(NS(data=b'image'))
        h.node.on_sample(NS(vector=NS(x=0., y=0., z=0.)))
        h.feedback(.3)
        self.assertEqual(h.commands()[-1], (100, 80))
        count = len(h.writes)
        h.tick(20)
        self.assertEqual(len(h.writes), count)
        h.feedback(20.1)  # no image age or lane-loss stop
        self.assertEqual(h.commands()[-1], (100, 80))

    def test_fragmented_corrupt_and_batched_feedback(self):
        h = SenderHarness()
        h.tick(0)
        h.feedback(.1)
        h.node.on_image(NS(data=b'image'))
        count = len(h.writes)
        bad = bytearray(h.diagnostic())
        bad[16] ^= 1
        h.tick(.2, bytes(bad))
        h.tick(.3, h.diagnostic()[:9])
        self.assertEqual(len(h.writes), count)
        h.tick(.4, h.diagnostic()[9:])
        self.assertEqual(len(h.writes), count + 1)
        h.tick(.5, h.diagnostic() * 3)
        self.assertEqual(len(h.writes), count + 2)

    def test_lane_loss_retains_visual_target_and_shutdown_sends_zero(self):
        h = SenderHarness()
        h.tick(0)
        h.node.on_image(NS(data=b'image'))
        h.node.on_sample(NS(vector=NS(x=120., y=1., z=0.)))
        h.feedback(.1)
        h.feedback(.2)
        angle = h.commands()[-1][1]
        self.assertGreater(angle, 80)
        target = h.node.controller.target
        h.node.on_sample(NS(vector=NS(x=0., y=0., z=0.)))
        h.feedback(.3)
        self.assertEqual(h.node.controller.target, target)
        self.assertEqual(h.commands()[-1][0], 100)
        self.assertGreaterEqual(h.commands()[-1][1], angle)
        h.node.destroy_node()  # no fresh feedback needed for explicit shutdown
        self.assertEqual(h.commands()[-1], (0, 80))

    def test_reconnect_starts_with_zero_even_when_feedback_is_already_queued(self):
        h = SenderHarness()
        h.node.on_image(NS(data=b'image'))
        h.feedback(0)
        self.assertEqual(h.commands(), [(0, 80)])
        h.feedback(.1)
        self.assertEqual(h.commands()[-1], (100, 80))
        h.tick(.2, b'')  # EOF, exercises actual close/reset
        self.assertIsNone(h.node.fd)
        self.assertFalse(h.node.stm32_ready)
        self.assertTrue(h.node.camera_ready)
        self.assertEqual(h.node.sent_speed, 100)  # offline must not claim stopped
        count = len(h.writes)
        h.tick(1)
        self.assertEqual(len(h.writes), count)
        h.feedback(2.3)
        self.assertEqual(h.commands()[-1], (0, 80))
        h.feedback(2.4)
        self.assertEqual(h.commands()[-1], (100, 80))

    def test_write_failure_returns_to_handshake(self):
        h = SenderHarness()
        h.tick(0)
        h.fail_write = True
        h.feedback(.1)
        self.assertIsNone(h.node.fd)
        self.assertIsNone(h.node.last_handshake)
        h.fail_write = False
        h.tick(2.2)
        self.assertEqual(h.commands(), [(0, 80), (0, 80)])


if __name__ == '__main__':
    unittest.main()
