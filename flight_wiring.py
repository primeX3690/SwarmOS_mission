"""
flight_wiring.py — main.py <-> px4_nav_bridge.py glue (PRIMARY PX4 path; px4_drone.py does not exist in this repo)
==================================================================================================================
main.py runs a PX4NavBridge in *shadow* on one simulated drone: the bridge only receives MEASURED inputs (noisy EKF/VIO velocity,
GPS fix with fix_type, like a real PX4 telemetry loop) and builds its own belief. The HUD shows how far that belief is from the
simulation's truth and from the simulation Navigator — a continuous parity check that the code which will run on real hardware
(mavsdk_bridge.py -> VISION_POSITION_ESTIMATE) behaves like the simulated navigator.

The shadow uses a proxy object, so it never replaces drone.nav of the real sim drone (PX4NavBridge.__init__ would do that).
"""
import math
from types import SimpleNamespace

from ursina import Vec3

from config import GNSS_RATE_HZ, GNSS_NOISE_SIGMA
from physics import apply_sensor_noise
from px4_nav_bridge import PX4NavBridge


class PX4Shadow:
    def __init__(self, drone):
        self.bind(drone)

    def bind(self, drone):
        self.drone = drone
        self.proxy = SimpleNamespace(position=Vec3(drone.position.x, drone.position.y, drone.position.z), state=drone.state,
                                     gnss_denied=False, estimated_position=None, nav=None, nav_sigma=0.0)
        self.bridge = PX4NavBridge(self.proxy)
        self._gps_t = 0.0
        self.err = 0.0
        self.fix_type = 3

    def step(self, dt, gnss_ok):
        d = self.drone
        self.proxy.position = Vec3(d.position.x, d.position.y, d.position.z)
        self.proxy.state = d.state
        # measured velocity (what PX4's EKF / VIO / optical flow would report): truth + noise
        mv = apply_sensor_noise(Vec3(d.velocity.x, 0, d.velocity.z), sigma=0.08)
        self.bridge.on_velocity(mv.x, mv.z, dt)
        self._gps_t += dt
        if self._gps_t >= 1.0 / max(GNSS_RATE_HZ, 1e-6):
            self._gps_t = 0.0
            self.fix_type = 3 if gnss_ok else 0
            fx = apply_sensor_noise(Vec3(d.position.x, 0, d.position.z), sigma=GNSS_NOISE_SIGMA)
            self.bridge.on_gps(fx.x, fx.z, self.fix_type)
        est = self.bridge.estimate()
        self.err = math.hypot(est.x - d.position.x, est.z - d.position.z)
        return self.err

    def label(self):
        return f"PX4 bridge (shadow D{self.drone.id}): err {self.err:.2f}m | fix {self.fix_type} | mode {self.bridge.nav.mode}"
