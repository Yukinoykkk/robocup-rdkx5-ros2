"""Exercise the actual ROS callback without needing ROS or Linux UART locally."""
import ast
from pathlib import Path
from types import SimpleNamespace as NS
import unittest

from carbot_vision.steering_control import SteeringController


class ScanAcceptanceTests(unittest.TestCase):
    def test_camera_stamp_does_not_gate_control(self):
        path = Path(__file__).resolve().parents[1] / 'carbot_vision/visual_steering_node.py'
        tree = ast.parse(path.read_text(encoding='utf-8'))
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef))
        callback = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'on_sample')
        times = iter([10., 11., 12., 13., 14.])
        namespace = {'time': NS(monotonic=lambda: next(times))}
        exec(compile(ast.Module(body=[callback], type_ignores=[]), str(path), 'exec'), namespace)
        node = NS(controller=SteeringController())
        # Old, zero, future, repeated and backwards stamps must not block results.
        for index, stamp in enumerate((1, 0, 2_000_000_000, 2_000_000_000, 1)):
            error = 100. if index % 2 == 0 else -100.
            msg = NS(header=NS(stamp=NS(sec=stamp, nanosec=0)),
                     vector=NS(x=error, y=1., z=0.))
            namespace['on_sample'](node, msg)
            self.assertEqual(node.controller.state, 'TRACK')
            self.assertEqual(node.controller.error_px, error)
            self.assertEqual(node.controller.last_sample, 10. + index)


if __name__ == '__main__':
    unittest.main()
