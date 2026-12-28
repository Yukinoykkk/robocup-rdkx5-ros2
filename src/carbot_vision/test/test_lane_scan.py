"""Synthetic bird-view rows for the boundary tracker."""
import unittest
from pathlib import Path

import numpy as np
import yaml

from carbot_vision.vision_utils import RoadLaneDetector


class LaneScanTests(unittest.TestCase):
    def setUp(self):
        path = Path(__file__).resolve().parents[2] / 'carbot_launch/config/road_vision.yaml'
        config = yaml.safe_load(path.read_text(encoding='utf-8'))['/carbot_vision_node']['ros__parameters']
        config['min_row_lane_width_px'] = 50
        config['max_hold_frames'] = 2
        self.detector = RoadLaneDetector(config)

    @staticmethod
    def mask(left=(30, 40), right=(150, 160), extra=()):
        mask = np.zeros((12, 200), dtype=np.uint8)
        for start, end in (left, right, *extra):
            if start is not None:
                mask[:, start:end] = 255
        return mask

    def test_inner_edges_and_first_frame_fit_points(self):
        left, right = self.detector._choose_points(self.mask(), 100)
        self.assertEqual(len(left), 6)
        self.assertEqual(left[-1], (101, 39))
        self.assertEqual(right[-1], (101, 150))

    def test_same_frame_center_moves_upward(self):
        mask = self.mask()
        for local_y in range(6):
            mask[local_y] = 0
            mask[local_y, 70:80] = 255
            mask[local_y, 190:200] = 255
        left, right = self.detector._choose_points(mask, 100)
        self.assertEqual(left[0], (111, 39))
        self.assertEqual(left[-1], (101, 79))
        self.assertEqual(right[-1], (101, 190))

    def test_reflection_and_narrow_pair_use_short_history(self):
        self.detector._choose_points(self.mask(), 100)
        left, right = self.detector._choose_points(
            self.mask(left=(50, 60), right=(170, 180), extra=((80, 90),)), 100)
        self.assertEqual(left[0], (111, 59))
        self.assertEqual(right[0], (111, 170))
        self.detector._choose_points(self.mask(left=(85, 95), right=(135, 145)), 100)
        self.assertEqual(self.detector.last_row_bounds[111], ((59, 1), (170, 1)))
        # Held values guide scanning but are not counted as new fit observations.
        left, right = self.detector._choose_points(self.mask(left=(None, None), right=(None, None)), 100)
        self.assertEqual((left, right), ([], []))
        self.assertEqual(self.detector.last_row_bounds[111], ((59, 2), (170, 2)))
        self.detector._choose_points(self.mask(left=(None, None), right=(None, None)), 100)
        self.assertEqual(self.detector.last_row_bounds, {})

    def test_reset_clears_rows_and_existing_fit_state(self):
        self.detector._choose_points(self.mask(), 100)
        self.detector.last_lane_width = 110
        self.detector.reset_tracking()
        self.assertEqual(self.detector.last_row_bounds, {})
        self.assertIsNone(self.detector.last_lane_width)

    def test_weighted_error_uses_all_rows_and_reduces_gap_influence(self):
        rows = range(0, 11, 2)
        self.detector.last_row_bounds = {
            y: ((y, 0), (y + 100, 0)) for y in rows
        }
        left_fit = np.array([0.0, 1.0, 0.0])
        right_fit = np.array([0.0, 1.0, 100.0])
        full_error = self.detector._weighted_center_error(left_fit, right_fit, 0, 10, 200)
        self.assertGreater(full_error, -45.0)
        self.assertLess(full_error, -40.0)
        self.detector.last_row_bounds.pop(10)
        gap_error = self.detector._weighted_center_error(left_fit, right_fit, 0, 10, 200)
        self.assertLess(gap_error, full_error)


if __name__ == '__main__':
    unittest.main()
