"""Run with numpy/OpenCV installed (also available on the RDK)."""
import unittest
from pathlib import Path

import numpy as np
import yaml

from carbot_vision.vision_utils import RoadLaneDetector


class LaneLossTests(unittest.TestCase):
    def test_blank_frames_do_not_reactivate_expired_fit(self):
        path = Path(__file__).resolve().parents[2] / 'carbot_launch/config/road_vision.yaml'
        config = yaml.safe_load(path.read_text(encoding='utf-8'))['/carbot_vision_node']['ros__parameters']
        detector = RoadLaneDetector(config)
        detector.last_left_fit = np.array([0., 0., 160.])
        detector.last_right_fit = np.array([0., 0., 480.])
        detector.last_lane_width = 320.
        blank = np.zeros((480, 640, 3), dtype=np.uint8)
        results = [detector.process(blank) for _ in range(16)]
        self.assertTrue(all(r['lane_valid'] and r['held'] for r in results[:4]))
        self.assertTrue(all(not r['lane_valid'] for r in results[4:]))
        # Actual observations can reacquire after expiration.
        detector._choose_points = lambda mask, row_offset: (
            [(y, 160.) for y in range(150, 401, 30)],
            [(y, 480.) for y in range(150, 401, 30)])
        recovered = detector.process(blank)
        self.assertTrue(recovered['lane_valid'])
        self.assertFalse(recovered['held'])


if __name__ == '__main__':
    unittest.main()
