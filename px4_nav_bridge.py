"""
px4_nav_bridge.py — Navigator ko real PX4 (SITL / hardware) se jodna
=====================================================================
Simulation mein `Navigator` ko true velocity milti hai aur sensor noise wahin inject hota
hai (navigation.update_swarm_navigation). Real PX4 mein TRUTH hoti hi nahi — sirf sensor
measurements hote hain. Is bridge mein sab *measured* inputs hain:

    on_velocity(vx, vz, dt)       PX4 EKF / VIO / optical-flow ki measured velocity
    on_gps(x, z, fix_type, ...)   GPS fix (fix_type >= 3 => GNSS usable; warna denied)
    on_landmark(x, z, sigma)      surveyed beacon se absolute fix
    cooperative_ranging(...)      UWB range measurements (comms-linked peers)

Output:
    bridge.estimate()             belief Vec3 (sim frame)  -> drone.estimated_position
    vision_position_args(...)     MAVLink VISION_POSITION_ESTIMATE args (GNSS-denied mein PX4 EKF
                                  ko fused estimate wapas dene ke liye)

FRAME: SwarmOS sim frame = (x=East, y=Up, z=North). PX4 local NED = (N, E, D).
Agar tumhare px4_drone.py ka mapping alag hai, `sim_from_ned` / `ned_from_sim` override karo.

px4_drone.py mein wiring (3 line):
    from px4_nav_bridge import PX4NavBridge
    self.navb = PX4NavBridge(self)                    # __init__ mein
    # telemetry loop mein (sim-frame values ke saath):
    self.navb.on_velocity(vx_e, vz_n, dt); self.navb.on_gps(x_e, z_n, gps_fix_type)
    # control code: nav_pos(drone) ab bridge ka belief deta hai
"""
import math

from ursina import Vec3

from config import GNSS_NOISE_SIGMA
from navigation import Navigator, cooperative_ranging, AIRBORNE_STATES

GPS_MIN_FIX_TYPE = 3          # MAVLink GPS_FIX_TYPE_3D_FIX


def sim_from_ned(n, e, d):
    """PX4 NED -> sim (x=East, y=Up, z=North)."""
    return Vec3(e, -d, n)


def ned_from_sim(v):
    """sim -> PX4 NED tuple (north, east, down)."""
    return (v.z, v.x, -v.y)


class PX4NavBridge:
    def __init__(self, drone, gps_min_fix=GPS_MIN_FIX_TYPE):
        self.drone = drone
        self.gps_min_fix = gps_min_fix
        self.nav = Navigator(drone.position.x, drone.position.z)
        drone.nav = self.nav
        drone.gnss_denied = False
        drone.estimated_position = Vec3(self.nav.x, drone.position.y, self.nav.z)

    # -- measured inputs ---------------------------------------------------
    def on_velocity(self, vx, vz, dt):
        if dt <= 1e-6 or self.drone.state not in AIRBORNE_STATES:     # grounded: ZUPT
            return
        self.nav.predict_measured(vx, vz, dt)
        self.nav.anchor_age += dt
        self._publish()

    def on_gps(self, x, z, fix_type, h_acc=None):
        """fix_type < gps_min_fix => GNSS denied (jam/spoof/no sky); fix ignore hota hai."""
        ok = fix_type >= self.gps_min_fix
        self.drone.gnss_denied = not ok
        self.nav.mode = 'GNSS' if ok else 'DEAD-RECKONING'
        if ok:
            self.nav.position_fix(x, z, max(h_acc or 0.0, GNSS_NOISE_SIGMA))
            self.nav.anchor_age = 0.0
            self._publish()
        return ok

    def on_landmark(self, x, z, sigma):
        self.nav.position_fix(x, z, sigma)
        self.nav.anchor_age = 0.0
        self._publish()

    def _publish(self):
        self.drone.estimated_position = Vec3(self.nav.x, self.drone.position.y, self.nav.z)
        self.drone.nav_sigma = self.nav.sigma()

    # -- outputs --------------------------------------------------------------
    def estimate(self):
        return Vec3(self.nav.x, self.drone.position.y, self.nav.z)

    def vision_position_args(self, t_us, yaw=0.0):
        """pymavlink: master.mav.vision_position_estimate_send(*args)  (usec, x, y, z, roll, pitch, yaw).
        GNSS-denied mein PX4 EKF2 (EKF2_EV_CTRL) ko ye estimate feed karo."""
        n, e, d = ned_from_sim(self.estimate())
        return (int(t_us), n, e, d, 0.0, 0.0, yaw)


def bridge_cooperative_ranging(bridges, links, dt, range_fn):
    """UWB ranging: `links` = [(i, j)], `range_fn(i, j)` = driver ka measured range (m).
    Navigator ka wahi gated/anchor-aware update jo simulation use karta hai."""
    drones = [b.drone for b in bridges]
    navs = [b.nav for b in bridges]
    cooperative_ranging(drones, navs, links, dt, range_fn)
    for b in bridges:
        b._publish()
