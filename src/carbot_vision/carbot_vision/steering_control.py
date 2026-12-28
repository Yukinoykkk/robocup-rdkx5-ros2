"""ROS-independent, stationary visual steering controller.

Command units are the existing STM32 protocol units, not measured servo degrees.
"""

from dataclasses import dataclass, asdict
import math


def clamp(value, low, high):
    return max(low, min(high, value))


@dataclass(frozen=True)
class SteeringConfig:
    left: float = 60.0
    center: float = 80.0
    right: float = 105.0
    kp: float = 0.8
    kd: float = 0.03  # seconds, acting on normalised error
    error_scale_px: float = 120.0
    deadband_px: float = 2.0
    filter_tau: float = 0.10
    derivative_tau: float = 0.08
    slew_rate: float = 60.0  # protocol command units / second

    def __post_init__(self):
        if not all(math.isfinite(v) for v in asdict(self).values()):
            raise ValueError('All steering parameters must be finite')
        if not 60 <= self.left < self.center < self.right <= 105:
            raise ValueError('Require 60 <= left < center < right <= 105')
        if self.center != 80:
            raise ValueError('Center must match the STM32 fail-safe command 80')
        if not (0 <= self.kp <= 5 and 0 <= self.kd <= 1):
            raise ValueError('Require kp in [0, 5], kd in [0, 1]')
        if self.error_scale_px <= 0 or not 0 <= self.deadband_px < self.error_scale_px:
            raise ValueError('Require 0 <= deadband_px < error_scale_px')
        if not (0 <= self.filter_tau <= 1 and 0 <= self.derivative_tau <= 1):
            raise ValueError('Filter time constants must be in [0, 1] seconds')
        if not 0 < self.slew_rate <= 180:
            raise ValueError('Require slew_rate in (0, 180]')


class SteeringController:
    def __init__(self, config=None):
        self.config = config or SteeringConfig()
        self.command = self.config.center
        self.last_step = None
        self.reset()

    def reset(self):
        """Clear image history without jumping the current output."""
        self.last_sample = None
        self.error_px = 0.0
        self.filtered_error = 0.0
        self.derivative = 0.0
        self.target = self.config.center
        self.state = 'CENTER'

    def configure(self, config):
        self.config = config
        self.command = clamp(self.command, config.left, config.right)
        self.reset()

    def observe(self, error_px, valid, now, held=False):
        c = self.config
        if not valid or not math.isfinite(error_px):
            # No new usable result: preserve the last target. Clear only PD
            # history so recovery cannot differentiate across invalid samples.
            self.last_sample = None
            self.derivative = 0.0
            self.state = 'HOLD_INVALID'
            return
        if held:
            # A held fit is not a new scan result.
            self.last_sample = None
            self.derivative = 0.0
            self.state = 'HOLD'
            return
        dt = None if self.last_sample is None else now - self.last_sample
        if dt is not None and dt <= 0:
            return
        raw = math.copysign(max(0.0, abs(error_px) - c.deadband_px), error_px)
        normalised = raw / c.error_scale_px
        if dt is None:
            self.filtered_error = normalised
            self.derivative = 0.0  # no D kick on acquisition/recovery
        else:
            previous = self.filtered_error
            alpha = dt / (c.filter_tau + dt)
            self.filtered_error += alpha * (normalised - self.filtered_error)
            slope = (self.filtered_error - previous) / max(dt, 0.001)
            d_alpha = dt / (c.derivative_tau + dt)
            self.derivative += d_alpha * (slope - self.derivative)
        self.last_sample = now
        self.error_px = error_px
        effort = clamp(c.kp * self.filtered_error + c.kd * self.derivative, -1.0, 1.0)
        span = c.right - c.center if effort >= 0 else c.center - c.left
        self.target = clamp(c.center + effort * span, c.left, c.right)
        self.state = 'TRACK'

    def step(self, now):
        c = self.config
        # A slow or absent next image does not cancel the last target.
        dt = 0.0 if self.last_step is None else clamp(now - self.last_step, 0.0, 0.1)
        self.last_step = now
        maximum_change = c.slew_rate * dt
        self.command += clamp(self.target - self.command, -maximum_change, maximum_change)
        self.command = clamp(self.command, c.left, c.right)
        return int(round(self.command))
