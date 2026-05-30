"""Alpha-Beta (g-h) filter for 2D Cartesian target tracking."""

import math


class AlphaBetaFilter:
    """Simple Alpha-Beta filter for position and velocity estimation."""

    def __init__(self, alpha: float = 0.6, beta: float = 0.3):
        self.alpha = alpha
        self.beta = beta
        self.x = 0.0
        self.y = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.initialized = False
        self._last_time = None

    def reset(self):
        self.initialized = False
        self._last_time = None

    def update(self, meas_x: float, meas_y: float, timestamp_sec: float):
        if not self.initialized:
            self.x = meas_x
            self.y = meas_y
            self.vx = 0.0
            self.vy = 0.0
            self.initialized = True
            self._last_time = timestamp_sec
            return self.x, self.y, self.vx, self.vy

        dt = max(timestamp_sec - self._last_time, 1e-6)
        self._last_time = timestamp_sec

        x_pred = self.x + self.vx * dt
        y_pred = self.y + self.vy * dt
        vx_pred = self.vx
        vy_pred = self.vy

        self.x = x_pred + self.alpha * (meas_x - x_pred)
        self.y = y_pred + self.alpha * (meas_y - y_pred)
        self.vx = vx_pred + (self.beta / dt) * (meas_x - x_pred)
        self.vy = vy_pred + (self.beta / dt) * (meas_y - y_pred)

        return self.x, self.y, self.vx, self.vy

    def predict(self, timestamp_sec: float):
        if not self.initialized or self._last_time is None:
            return self.x, self.y, self.vx, self.vy

        dt = max(timestamp_sec - self._last_time, 0.0)
        return (
            self.x + self.vx * dt,
            self.y + self.vy * dt,
            self.vx,
            self.vy,
        )


def polar_to_cartesian(range_m: float, bearing_rad: float):
    """Convert polar (range, bearing) to Cartesian relative to radar."""
    x = range_m * math.sin(bearing_rad)
    y = range_m * math.cos(bearing_rad)
    return x, y


def normalize_angle(angle: float) -> float:
    """Normalize angle to [-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def angle_difference(a: float, b: float) -> float:
    """Smallest signed difference between two angles."""
    return normalize_angle(a - b)
