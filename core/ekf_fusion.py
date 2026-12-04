"""Six-state EKF-style fusion for VIO/IMU, LiDAR altitude, barometer and GPS."""

import numpy as np


class EKF3:
    """State is XYZ position followed by XYZ velocity; units are caller-defined."""

    def __init__(self, position=(0.0, 0.0, 0.0), gps_gate=16.27):
        self.x = np.zeros(6, dtype=float)
        self.x[:3] = np.asarray(position, dtype=float)
        self.P = np.diag([4.0, 4.0, 4.0, 1.0, 1.0, 1.0])
        self.gps_gate = float(gps_gate)
        self.gps_available = True
        self.rejected_gps = 0
        self.accepted_gps = 0

    def predict(self, accel=(0.0, 0.0, 0.0), dt=0.01, wind_sigma=0.0, low_light=False):
        if not np.isfinite(dt) or dt <= 0.0:
            raise ValueError('dt must be finite and positive')
        a = np.asarray(accel, dtype=float)
        if a.shape != (3,) or not np.all(np.isfinite(a)):
            raise ValueError('accel must contain three finite values')
        F = np.eye(6)
        F[:3, 3:] = np.eye(3) * dt
        B = np.zeros((6, 3))
        B[:3, :] = np.eye(3) * (0.5 * dt * dt)
        B[3:, :] = np.eye(3) * dt
        self.x = F @ self.x + B @ a
        noise = 0.03 + max(0.0, float(wind_sigma))
        Q = np.diag([noise * dt] * 3 + [noise * 2.0 * dt] * 3)
        if low_light:
            Q[:3, :3] *= 2.0
            Q[3:, 3:] *= 2.0
        self.P = F @ self.P @ F.T + Q

    def _observe(self, indices, values, variances, gate=None):
        z = np.asarray(values, dtype=float)
        if not np.all(np.isfinite(z)):
            return False
        H = np.zeros((len(indices), 6))
        for row, col in enumerate(indices):
            H[row, col] = 1.0
        R = np.diag(np.asarray(variances, dtype=float))
        innovation = z - H @ self.x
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
        I_KH = np.eye(6) - K @ H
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

    @property
    def position(self):
        return tuple(float(v) for v in self.x[:3])

    @property
    def velocity(self):
        return tuple(float(v) for v in self.x[3:])
