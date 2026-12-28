"""Compare native and reference scanners on the same deterministic sequences."""
import unittest
from pathlib import Path
import numpy as np
import yaml
from carbot_vision.vision_utils import RoadLaneDetector


class NativeEquivalenceTests(unittest.TestCase):
    def setUp(self):
        path = Path(__file__).resolve().parents[2] / 'carbot_launch/config/road_vision.yaml'
        cfg = yaml.safe_load(path.read_text(encoding='utf-8'))['/carbot_vision_node']['ros__parameters']
        self.native = RoadLaneDetector(dict(cfg, scan_backend='cpp'))
        self.reference = RoadLaneDetector(dict(cfg, scan_backend='python'))

    def compare(self, mask, offset=144):
        actual = self.native._choose_points(mask, offset)
        expected = self.reference._choose_points(mask, offset)
        self.assertEqual(actual, expected)
        self.assertEqual(self.native.last_row_bounds, self.reference.last_row_bounds)

    def test_random_sequence_edges_noise_gaps_and_resets(self):
        rng = np.random.default_rng(607)
        for frame in range(120):
            # Non-contiguous input exercises buffer strides, not only packed rows.
            mask = np.zeros((37, 1280), dtype=np.uint8)[:, ::2]
            shift = int(40 * np.sin(frame * 0.15))
            for y in range(mask.shape[0]):
                for start, end in [(0, 5), (150 + shift + y, 160 + shift + y),
                                   (470 + shift + y, 482 + shift + y), (635, 640)]:
                    if rng.random() > 0.15:
                        mask[y, max(0, start):min(640, end)] = 255
                for _ in range(4):
                    start = int(rng.integers(0, 635))
                    mask[y, start:start + int(rng.integers(1, 10))] = 255
            if frame % 13 < 6:
                mask[:] = 0
            if frame % 23 == 0:
                self.native.reset_tracking()
                self.reference.reset_tracking()
            self.compare(mask)
            for detector in (self.native, self.reference):
                detector.last_lane_width = 320.0
                detector.last_left_fit = np.array([0.0001, 0.01, 130.0], dtype=np.float32)
                detector.last_right_fit = np.array([0.0001, 0.01, 450.0], dtype=np.float32)

    def test_full_pipeline_same_error_and_history(self):
        for detector in (self.native, self.reference):
            detector.cfg.update(roi_top_left=[0., 0.], roi_top_right=[1., 0.],
                                roi_bottom_left=[0., 1.], roi_bottom_right=[1., 1.])
        for frame in range(24):
            image = np.zeros((480, 640, 3), np.uint8)
            if frame < 12 or frame > 19:
                for y in range(480):
                    x = int(140 + 0.0003 * (y - 240) ** 2 + frame)
                    image[y, x:x+8] = 255
                    image[y, x+320:x+328] = 255
            actual, expected = self.native.process(image), self.reference.process(image)
            for key in ('lane_valid', 'held', 'steering_error', 'lane_width_px'):
                self.assertAlmostEqual(actual[key], expected[key], places=8, msg=key)
            self.assertEqual(self.native.last_row_bounds, self.reference.last_row_bounds)


if __name__ == '__main__':
    unittest.main()
