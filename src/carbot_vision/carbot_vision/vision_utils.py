import time

import cv2
import numpy as np


class RoadLaneDetector:
    """Track the centre of a lane bounded by white solid and dashed markings."""

    def __init__(self, config):
        self.cfg = config
        self.scan_backend = config.get('scan_backend', 'cpp')
        self.native_scan = None
        if self.scan_backend == 'cpp':
            # Fail visibly if the board extension was not built; no silent fallback.
            from carbot_vision._lane_scan_core import LaneScanner
            self.native_scan = LaneScanner()
        elif self.scan_backend != 'python':
            raise ValueError('scan_backend must be cpp or python')
        self.last_left_fit = None
        self.last_right_fit = None
        self.last_lane_width = None
        self.hold_frames = 0
        self.last_row_bounds = {}

    @staticmethod
    def _point_from_ratio(point, width, height):
        return [int(point[0] * width), int(point[1] * height)]

    def _roi_points(self, width, height):
        return np.float32([
            self._point_from_ratio(self.cfg['roi_top_left'], width, height),
            self._point_from_ratio(self.cfg['roi_top_right'], width, height),
            self._point_from_ratio(self.cfg['roi_bottom_right'], width, height),
            self._point_from_ratio(self.cfg['roi_bottom_left'], width, height),
        ])

    def _white_mask(self, bird_bgr):
        hsv = cv2.cvtColor(bird_bgr, cv2.COLOR_BGR2HSV)
        lab = cv2.cvtColor(bird_bgr, cv2.COLOR_BGR2LAB)
        hsv_white = cv2.inRange(
            hsv,
            np.array([0, 0, self.cfg['white_min_v']], dtype=np.uint8),
            np.array([180, self.cfg['white_max_s'], 255], dtype=np.uint8),
        )
        lab_white = cv2.inRange(lab[:, :, 0], self.cfg['white_min_l'], 255)
        mask = cv2.bitwise_and(hsv_white, lab_white)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        return cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

    def reset_tracking(self):
        self.last_left_fit = None
        self.last_right_fit = None
        self.last_lane_width = None
        self.hold_frames = 0
        self.last_row_bounds = {}

    @staticmethod
    def _segments(row, min_width):
        starts = np.flatnonzero(np.diff(np.r_[0, row > 0, 0]) == 1)
        ends = np.flatnonzero(np.diff(np.r_[0, row > 0, 0]) == -1)
        return [((start + end) * 0.5, start, end) for start, end in zip(starts, ends)
                if end - start >= min_width]

    @staticmethod
    def _evaluate(fit, y):
        return float(np.polyval(fit, y)) if fit is not None else None

    def _choose_points(self, mask, row_offset):
        if self.native_scan is not None:
            left, right, history = self.native_scan.choose(
                mask, row_offset, self.cfg, self.last_row_bounds,
                self.last_left_fit, self.last_right_fit, self.last_lane_width)
            self.last_row_bounds = history
            return left, right
        return self._choose_points_python(mask, row_offset)

    def _choose_points_python(self, mask, row_offset):
        height, width = mask.shape
        y_values = range(height - 1, -1, -2)
        min_width = width * self.cfg['min_lane_width_ratio']
        max_width = width * self.cfg['max_lane_width_ratio']
        expected_width = self.last_lane_width or width * 0.52
        min_row_width = self.cfg['min_row_lane_width_px']
        max_age = self.cfg['max_hold_frames']
        previous = self.last_row_bounds
        current = {}
        left_points, right_points = [], []
        running_center = None

        for local_y in y_values:
            y = local_y + row_offset
            candidates = self._segments(mask[local_y], self.cfg['min_segment_width'])
            old_left, old_right = previous.get(y, (None, None))
            if running_center is None:
                if old_left is not None and old_right is not None:
                    anchor = (old_left[0] + old_right[0]) * 0.5
                elif self.last_left_fit is not None and self.last_right_fit is not None:
                    anchor = (self._evaluate(self.last_left_fit, y) +
                              self._evaluate(self.last_right_fit, y)) * 0.5
                else:
                    anchor = width * 0.5
            else:
                anchor = running_center

            if not previous:
                pairs = [(a[2] - 1, b[1]) for a in candidates for b in candidates
                         if a[2] <= b[1] and min_width <= b[1] - (a[2] - 1) <= max_width]
                left, right = min(
                    pairs,
                    key=lambda pair: abs((pair[1] - pair[0]) - expected_width)
                    + 0.25 * abs((pair[0] + pair[1]) * 0.5 - anchor),
                ) if pairs else (None, None)
                if not pairs:
                    left_options = [end - 1 for _, _, end in candidates if end <= anchor]
                    right_options = [start for _, start, _ in candidates if start >= anchor]
                    left = max(left_options) if left_options else None
                    right = min(right_options) if right_options else None
            else:
                left_options = [end - 1 for _, start, end in candidates if end <= anchor]
                right_options = [start for _, start, end in candidates if start >= anchor]
                left = next((x for x in sorted(left_options, reverse=True)
                             if old_left is None or abs(x - old_left[0]) <= width * 0.18), None)
                right = next((x for x in sorted(right_options)
                              if old_right is None or abs(x - old_right[0]) <= width * 0.18), None)

            if left is not None and right is not None and previous and right - left < min_row_width:
                left = right = None
            if left is None and old_left is not None and old_left[1] < max_age:
                left_entry = (old_left[0], old_left[1] + 1)
            else:
                left_entry = (left, 0) if left is not None else None
            if right is None and old_right is not None and old_right[1] < max_age:
                right_entry = (old_right[0], old_right[1] + 1)
            else:
                right_entry = (right, 0) if right is not None else None
            if (previous and left_entry is not None and right_entry is not None and
                    right_entry[0] - left_entry[0] < min_row_width):
                left_entry = ((old_left[0], old_left[1] + 1)
                              if old_left is not None and old_left[1] < max_age else None)
                right_entry = ((old_right[0], old_right[1] + 1)
                               if old_right is not None and old_right[1] < max_age else None)
            if left_entry is not None or right_entry is not None:
                current[y] = (left_entry, right_entry)
            if left_entry is not None and right_entry is not None:
                running_center = (left_entry[0] + right_entry[0]) * 0.5
            elif left_entry is not None:
                running_center = left_entry[0] + expected_width * 0.5
            elif right_entry is not None:
                running_center = right_entry[0] - expected_width * 0.5
            if left_entry is not None and left_entry[1] == 0:
                left_points.append((y, left_entry[0]))
            if right_entry is not None and right_entry[1] == 0:
                right_points.append((y, right_entry[0]))
        self.last_row_bounds = current
        return left_points, right_points

    @staticmethod
    def _nearest(values, target, limit, exclude=None):
        if target is None:
            return None
        allowed = [value for value in values if value != exclude and abs(value - target) <= limit]
        return min(allowed, key=lambda value: abs(value - target)) if allowed else None

    @staticmethod
    def _fit(points):
        if len(points) < 4:
            return None
        values = np.asarray(points, dtype=np.float32)
        y, x = values[:, 0], values[:, 1]
        fit = np.polyfit(y, x, 2)
        residual = np.abs(x - np.polyval(fit, y))
        kept = residual < max(12.0, np.percentile(residual, 75) * 1.5)
        return np.polyfit(y[kept], x[kept], 2) if np.count_nonzero(kept) >= 4 else fit

    @staticmethod
    def _smooth(previous, current, alpha=0.45):
        return current if previous is None else alpha * current + (1.0 - alpha) * previous

    def _weighted_center_error(self, left_fit, right_fit, scan_top, scan_bottom, width):
        rows = np.arange(scan_bottom, scan_top - 1, -2, dtype=np.float64)
        near_ratio = (rows - scan_top) / max(1, scan_bottom - scan_top)
        weights = np.maximum(0.0, self.cfg['heading_weight'] + self.cfg['lateral_weight'] * near_ratio)
        for index, row in enumerate(rows.astype(np.int32)):
            bounds = self.last_row_bounds.get(int(row), (None, None))
            observed = sum(entry is not None and entry[1] == 0 for entry in bounds)
            if observed == 0:
                weights[index] *= 0.25
            elif observed == 1:
                weights[index] *= 0.5
        centers = (np.polyval(left_fit, rows) + np.polyval(right_fit, rows)) * 0.5
        errors = centers - width * 0.5
        return float(np.average(errors, weights=weights)) if np.any(weights) else float(np.mean(errors))

    def process(self, frame):
        stage_start = time.perf_counter_ns()
        image_h, image_w = frame.shape[:2]
        bird_w, bird_h = int(self.cfg['bird_width']), int(self.cfg['bird_height'])
        src = self._roi_points(image_w, image_h)
        dst = np.float32([[0, 0], [bird_w - 1, 0], [bird_w - 1, bird_h - 1], [0, bird_h - 1]])
        transform = cv2.getPerspectiveTransform(src, dst)
        bird = cv2.warpPerspective(frame, transform, (bird_w, bird_h))
        scan_top = int(np.clip(self.cfg['scan_top_row'], 0, bird_h - 2))
        scan_bottom = int(np.clip(self.cfg['scan_bottom_row'], scan_top + 1, bird_h - 1))
        processing_view = bird[scan_top:scan_bottom + 1, :]
        warp_end = time.perf_counter_ns()
        mask = self._white_mask(processing_view)
        mask_end = time.perf_counter_ns()
        left_points, right_points = self._choose_points(mask, scan_top)
        scan_end = time.perf_counter_ns()
        left_fit = self._fit(left_points)
        right_fit = self._fit(right_points)
        if left_fit is not None and right_fit is not None:
            sample_y = np.linspace(scan_top, scan_bottom, 12)
            widths = np.polyval(right_fit, sample_y) - np.polyval(left_fit, sample_y)
            widths = widths[(widths > bird_w * 0.15) & (widths < bird_w * 0.98)]
            if len(widths):
                measured_width = float(np.median(widths))
                self.last_lane_width = measured_width if self.last_lane_width is None else (
                    0.35 * measured_width + 0.65 * self.last_lane_width)

        estimated_left = estimated_right = False
        if self.last_lane_width is not None:
            if left_fit is None and right_fit is not None:
                left_fit = right_fit.copy()
                left_fit[2] -= self.last_lane_width
                estimated_left = True
            elif right_fit is None and left_fit is not None:
                right_fit = left_fit.copy()
                right_fit[2] += self.last_lane_width
                estimated_right = True

        lane_valid = left_fit is not None and right_fit is not None
        held = False
        if lane_valid:
            self.last_left_fit = self._smooth(self.last_left_fit, left_fit)
            self.last_right_fit = self._smooth(self.last_right_fit, right_fit)
            self.hold_frames = 0
            left_fit, right_fit = self.last_left_fit, self.last_right_fit
        elif self.last_left_fit is not None and self.last_right_fit is not None and self.hold_frames < self.cfg['max_hold_frames']:
            self.hold_frames += 1
            left_fit, right_fit = self.last_left_fit, self.last_right_fit
            lane_valid, held = True, True
        else:
            # An expired fit must not become valid again on the next blank frame.
            self.last_left_fit = None
            self.last_right_fit = None
            self.last_row_bounds = {}

        lateral_error = heading_error = steering_error = suggested_steering = 0.0
        lane_width = float(self.last_lane_width or 0.0)
        if lane_valid:
            scan_span = scan_bottom - scan_top
            near_y = int(round(scan_top + scan_span * 0.93))
            far_y = int(round(scan_top + scan_span * 0.33))
            center_near = (np.polyval(left_fit, near_y) + np.polyval(right_fit, near_y)) * 0.5
            center_far = (np.polyval(left_fit, far_y) + np.polyval(right_fit, far_y)) * 0.5
            lateral_error = float(center_near - bird_w * 0.5)
            heading_error = float(center_far - center_near)
            steering_error = self._weighted_center_error(left_fit, right_fit, scan_top, scan_bottom, bird_w)
            suggested_steering = float(np.clip(-self.cfg['steering_gain'] * steering_error, -1.0, 1.0))

        fit_end = time.perf_counter_ns()
        return {
            'mask': mask,
            'scan_top_row': scan_top,
            'scan_bottom_row': scan_bottom,
            'left_fit': left_fit,
            'right_fit': right_fit,
            'estimated_left': estimated_left,
            'estimated_right': estimated_right,
            'lateral_error_px': lateral_error,
            'heading_error_px': heading_error,
            'steering_error': steering_error,
            'suggested_steering': suggested_steering,
            'lane_width_px': lane_width,
            'lane_valid': lane_valid,
            'held': held,
            'timing_ms': {
                'warp': (warp_end - stage_start) / 1e6,
                'mask': (mask_end - warp_end) / 1e6,
                'scan': (scan_end - mask_end) / 1e6,
                'fit': (fit_end - scan_end) / 1e6,
            },
        }

    @staticmethod
    def draw_mask_result(result):
        """Draw only the threshold result and fitted lane features."""
        visual = cv2.cvtColor(result['mask'], cv2.COLOR_GRAY2BGR)
        height, width = visual.shape[:2]
        cv2.line(visual, (width // 2, 0), (width // 2, height - 1), (0, 0, 255), 1)
        if not result['lane_valid']:
            return visual

        scan_top = result['scan_top_row']
        scan_bottom = result['scan_bottom_row']
        y_global = np.arange(scan_top, scan_bottom + 1, dtype=np.int32)
        y_local = y_global - scan_top
        left = np.polyval(result['left_fit'], y_global).astype(np.int32)
        right = np.polyval(result['right_fit'], y_global).astype(np.int32)
        left = np.clip(left, 0, width - 1)
        right = np.clip(right, 0, width - 1)
        center = ((left + right) * 0.5).astype(np.int32)
        left_color = (0, 255, 255) if result['estimated_left'] else (0, 255, 0)
        right_color = (0, 255, 255) if result['estimated_right'] else (0, 255, 0)
        cv2.polylines(visual, [np.column_stack([left, y_local])], False, left_color, 2)
        cv2.polylines(visual, [np.column_stack([right, y_local])], False, right_color, 2)
        cv2.polylines(visual, [np.column_stack([center, y_local])], False, (255, 0, 0), 2)
        return visual
