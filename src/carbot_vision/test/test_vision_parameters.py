"""Check live tuning without importing ROS on the local test machine."""
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest


class VisionParameterTests(unittest.TestCase):
    @staticmethod
    def callback():
        path = Path(__file__).resolve().parents[1] / 'carbot_vision/vision_node.py'
        tree = ast.parse(path.read_text(encoding='utf-8'))
        cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == 'RoadVisionNode')
        method = next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == 'on_parameters')
        namespace = {'SetParametersResult': SimpleNamespace}
        exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), 'exec'), namespace)
        return namespace['on_parameters']

    @staticmethod
    def node(fail=False):
        values = dict(white_max_s=90, white_min_v=170, white_min_l=175,
                      scan_top_row=144, scan_bottom_row=403,
                      min_segment_width=4, min_row_lane_width_px=140)
        detector = SimpleNamespace(cfg={**values, 'bird_width': 640}, resets=0)
        detector.reset_tracking = lambda: setattr(detector, 'resets', detector.resets + 1)
        node = SimpleNamespace(detector=detector, persistence_file='vision_persistent.yaml', saved=[])
        node.get_parameter = lambda name: SimpleNamespace(value=values[name] if name in values else 480)

        def save(updates):
            if fail:
                raise OSError('disk full')
            node.saved.append(updates)

        node.save_persistent_parameters = save
        return node

    def test_failed_save_does_not_apply_or_reset_tracking(self):
        node = self.node(fail=True)
        result = self.callback()(node, [SimpleNamespace(name='scan_top_row', value=150),
                                        SimpleNamespace(name='min_segment_width', value=7)])
        self.assertFalse(result.successful)
        self.assertEqual(node.detector.cfg['scan_top_row'], 144)
        self.assertEqual(node.detector.cfg['min_segment_width'], 4)
        self.assertEqual(node.detector.resets, 0)

    def test_success_applies_both_new_controls(self):
        node = self.node()
        updates = [SimpleNamespace(name='min_segment_width', value=7),
                   SimpleNamespace(name='min_row_lane_width_px', value=160)]
        result = self.callback()(node, updates)
        self.assertTrue(result.successful)
        self.assertEqual(node.saved, [{'min_segment_width': 7, 'min_row_lane_width_px': 160}])
        self.assertEqual(node.detector.cfg['min_segment_width'], 7)
        self.assertEqual(node.detector.cfg['min_row_lane_width_px'], 160)


if __name__ == '__main__':
    unittest.main()
