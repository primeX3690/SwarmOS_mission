"""EKF3 fusion for position, velocity and IMU-propagated Euler attitude."""

import math
import numpy as np


class EKF3:
    """State is XYZ position, XYZ velocity, then roll/pitch/yaw in radians."""

    def __init__(self, position=(0.0, 0.0, 0.0), gps_gate=16.27):
        self.x = np.zeros(9, dtype=float)
        self.x[:3] = np.asarray(position, dtype=float)
        self.P = np.diag([4.0, 4.0, 4.0, 1.0, 1.0, 1.0, 0.25, 0.25, 0.25])
        self.gps_gate = float(gps_gate)
        self.gps_available = True
        self.rejected_gps = 0
        self.accepted_gps = 0

    def predict(self, accel=(0.0, 0.0, 0.0), dt=0.01, wind_sigma=0.0,
                low_light=False, gyro=(0.0, 0.0, 0.0)):
        if not np.isfinite(dt) or dt <= 0.0:
            raise ValueError('dt must be finite and positive')
        a = np.asarray(accel, dtype=float)
        if a.shape != (3,) or not np.all(np.isfinite(a)):
            raise ValueError('accel must contain three finite values')
        rates = np.asarray(gyro, dtype=float)
        if rates.shape != (3,) or not np.all(np.isfinite(rates)):
            raise ValueError('gyro must contain three finite p, q, r rates')
        roll, pitch, _yaw = self.x[6:9]
        p, q, r = rates
        cos_pitch = math.cos(pitch)
        safe_cos_pitch = math.copysign(max(abs(cos_pitch), 1e-4), cos_pitch)
        angle_rates = np.array((
            p + q * math.sin(roll) * math.tan(pitch) + r * math.cos(roll) * math.tan(pitch),
            q * math.cos(roll) - r * math.sin(roll),
            (q * math.sin(roll) + r * math.cos(roll)) / safe_cos_pitch,
        ))
        F = np.eye(9)
        F[:3, 3:6] = np.eye(3) * dt
        B = np.zeros((9, 3))
        B[:3, :] = np.eye(3) * (0.5 * dt * dt)
        B[3:6, :] = np.eye(3) * dt
        self.x = F @ self.x + B @ a
        self.x[6:9] += angle_rates * dt
        self.x[6:9] = (self.x[6:9] + math.pi) % (2.0 * math.pi) - math.pi
        self._last_gyro = rates.copy()
        noise = 0.03 + max(0.0, float(wind_sigma))
        Q = np.diag([noise * dt] * 3 + [noise * 2.0 * dt] * 3 + [0.002 * dt] * 3)
        if low_light:
            Q[:6, :6] *= 2.0
        self.P = F @ self.P @ F.T + Q

    def _observe(self, indices, values, variances, gate=None):
        z = np.asarray(values, dtype=float)
        if not np.all(np.isfinite(z)):
            return False
        H = np.zeros((len(indices), 9))
        for row, col in enumerate(indices):
            H[row, col] = 1.0
        R = np.diag(np.asarray(variances, dtype=float))
        innovation = z - H @ self.x
        for row, col in enumerate(indices):
            if col >= 6:
                innovation[row] = (innovation[row] + math.pi) % (2.0 * math.pi) - math.pi
        S = H @ self.P @ H.T + R
        try:
            S_inv = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            return False
        distance = float(innovation.T @ S_inv @ innovation)
        if gate is not None and distance > gate:
            return False
        K = self.P @ H.T @ S_inv
        self.x = self.x + K @ innovation
        I_KH = np.eye(9) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        return True

    def update_optical_flow(self, vx, vz, quality=1.0, low_light=False):
        quality = min(1.0, max(0.05, float(quality)))
        variance = (0.08 / quality) ** 2 * (4.0 if low_light else 1.0)
        return self._observe((3, 5), (vx, vz), (variance, variance))

    def update_lidar_altitude(self, altitude, variance=0.04):
        return self._observe((1,), (altitude,), (variance,))

    def update_barometer(self, altitude, variance=0.64):
        return self._observe((1,), (altitude,), (variance,))

    def update_gps(self, position, variance=0.25, available=True):
        self.gps_available = bool(available)
        if not self.gps_available:
            return False
        accepted = self._observe((0, 1, 2), position, (variance,) * 3, gate=self.gps_gate)
        if accepted:
            self.accepted_gps += 1
        else:
            self.rejected_gps += 1
        return accepted

    def update_attitude(self, attitude, variance=0.01):
        """Fuse a measured (roll, pitch, yaw) triple in radians."""
        values = np.asarray(attitude, dtype=float)
        if values.shape != (3,) or not np.all(np.isfinite(values)):
            return False
        return self._observe((6, 7, 8), values, (variance,) * 3)

    @property
    def position(self):
        return tuple(float(v) for v in self.x[:3])

    @property
    def velocity(self):
        return tuple(float(v) for v in self.x[3:6])

    @property
    def attitude(self):
        return tuple(float(v) for v in self.x[6:9])

    @property
    def angular_rates(self):
        return tuple(float(v) for v in self._last_gyro) if hasattr(self, '_last_gyro') else (0.0, 0.0, 0.0)
