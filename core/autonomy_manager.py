"""Hysteretic GCS/edge mode selection from radio quality and link distance."""


class AutonomyManager:
    LINK_ACTIVE = 'LINK_ACTIVE'
    EDGE_AUTONOMOUS = 'EDGE_AUTONOMOUS'

    def __init__(self, max_distance_m=500.0, min_rssi_dbm=-85.0, recovery_distance_m=400.0,
                 recovery_rssi_dbm=-78.0, loss_hold_s=0.5, recovery_hold_s=2.0):
        if recovery_distance_m >= max_distance_m or recovery_rssi_dbm <= min_rssi_dbm:
            raise ValueError('recovery thresholds must be strictly inside link-loss thresholds')
        self.max_distance_m = float(max_distance_m)
        self.min_rssi_dbm = float(min_rssi_dbm)
        self.recovery_distance_m = float(recovery_distance_m)
        self.recovery_rssi_dbm = float(recovery_rssi_dbm)
        self.loss_hold_s = float(loss_hold_s)
        self.recovery_hold_s = float(recovery_hold_s)
        self.mode = self.LINK_ACTIVE
        self._weak_for = 0.0
        self._strong_for = 0.0

    def update(self, distance_m, rssi_dbm, dt):
        if dt < 0:
            raise ValueError('dt must not be negative')
        weak = distance_m >= self.max_distance_m or rssi_dbm <= self.min_rssi_dbm
        strong = distance_m <= self.recovery_distance_m and rssi_dbm >= self.recovery_rssi_dbm
        if self.mode == self.LINK_ACTIVE:
            self._weak_for = self._weak_for + dt if weak else 0.0
            if self._weak_for >= self.loss_hold_s:
                self.mode = self.EDGE_AUTONOMOUS
                self._strong_for = 0.0
        else:
            self._strong_for = self._strong_for + dt if strong else 0.0
            if self._strong_for >= self.recovery_hold_s:
                self.mode = self.LINK_ACTIVE
                self._weak_for = 0.0
        return self.mode

    @property
    def gcs_sync_enabled(self):
        return self.mode == self.LINK_ACTIVE

    def select_command(self, gcs_command, onboard_command):
        """Use GCS commands only while the link mode is active; otherwise use onboard output."""
        return gcs_command if self.gcs_sync_enabled else onboard_command
