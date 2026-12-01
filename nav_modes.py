"""
nav_modes.py — Navigation layer in 3 modes + GPS trust check  (brief point H)
===========================================================================
Layer jo EXISTING navigation.Navigator (4-state Kalman, VIO/INS + GNSS + landmark + UWB) ke upar baithta hai:

  FULL      GPS + RTK (internet/gateway corrections)   -> sigma RTK_NOISE_SIGMA (cm-level)
  DEGRADED  GPS only, no internet                      -> sigma GNSS_NOISE_SIGMA
  DENIED    VIO + IMU + baro + optical-flow (+UWB peers, +terrain map fixes) -> drift, bounded by fixes

Seamless switching: mode change pe filter reset NAHI hota, mission state touch nahi hota — sirf measurement
mix (aur isliye accuracy / sigma) badalta hai. Navigator.s / P continuous rehte hain.

GNSSGuard (spoof / consistency check) — 3 layers:
  1. Innovation gate  : fix vs filter prediction, filter ki apni covariance ke saath (chi2). Jump-spoof pakadta hai.
  2. Displacement test: GNSS displacement over 2 s / 10 s  vs  INS/VIO displacement over the same window.
                        Slow 'drag-off' spoof (jo gate ke andar rehta hai) isse pakda jaata hai.
  3. Rollback         : flag lagte hi filter state us snapshot pe wapas jaata hai jo spoof se PEHLE ka tha,
                        phir INS displacement replay hota hai — spoof se ho chuka damage undo.
  Flag ke baad GNSS GNSS_GUARD_HOLD s ignore; wapas tabhi trust jab GNSS_GUARD_RETRUST_N fixes lagataar
  DR-belief aur INS ke saath consistent hon.

HONEST LIMITS (report mein bhi likho): bahut slow spoof (INS-drift ke barabar rate) detect nahi ho sakta —
detection threshold = INS/VIO drift noise floor. Dono (spoof + denial) saath ho to swarm-level cross-check
(UWB peers / terrain match) hi ground truth deta hai.
"""
import math
from collections import deque

from config import (
    GNSS_NOISE_SIGMA, GNSS_RATE_HZ, RTK_NOISE_SIGMA, INS_VELOCITY_NOISE,
    GNSS_GUARD_GATE, GNSS_GUARD_DISP_GATE, GNSS_GUARD_WINDOWS, GNSS_GUARD_HOLD, GNSS_GUARD_RETRUST_N,
    SENSOR_GRADE,
)
from navigation import ensure_nav

MODES = ('FULL', 'DEGRADED', 'DENIED')
SOURCES = {
    'FULL': 'GPS+RTK + VIO/IMU fusion',
    'DEGRADED': 'GPS (no RTK, no internet) + VIO/IMU fusion',
    'DENIED': 'VIO + IMU + baro + optical-flow (+UWB peers, +terrain-map fixes)',
}


class GNSSGuard:
    def __init__(self, fix_rate=GNSS_RATE_HZ, windows=GNSS_GUARD_WINDOWS, hold=GNSS_GUARD_HOLD,
                 gate=GNSS_GUARD_GATE, disp_gate=GNSS_GUARD_DISP_GATE, retrust_n=GNSS_GUARD_RETRUST_N,
                 rtk_sigma=RTK_NOISE_SIGMA):
        self.dt = 1.0 / fix_rate
        self.windows, self.hold, self.gate, self.disp_gate = tuple(windows), hold, gate, disp_gate
        self.retrust_n, self.rtk_sigma = retrust_n, rtk_sigma
        self.t = 0.0
        self.hist = deque(maxlen=int(max(windows) * fix_rate) + 50)       # (t, zx, zz, ins_x, ins_z, sigma_used)
        self.snaps = deque(maxlen=60)                                      # (t, s, P, ins_x, ins_z)
        self._t_snap = -1.0
        self.suspect = False
        self.suspect_until = 0.0
        self.ok_streak = 0
        self.consec_rej = 0
        self.events = []             # [(t, text)]
        self.rejected = 0
        self.accepted = 0
        self.first_flag_t = None

    # -- helpers ------------------------------------------------------------
    @staticmethod
    def _innov_m2(nav, zx, zz, r_sig):
        yx, yz = zx - nav.s[0], zz - nav.s[1]
        sxx, sxz, szz = nav.P[0][0] + r_sig ** 2, nav.P[0][1], nav.P[1][1] + r_sig ** 2
        det = sxx * szz - sxz ** 2
        if det <= 1e-12:
            return float('inf')
        return (szz * yx * yx - 2 * sxz * yx * yz + sxx * yz * yz) / det

    def _disp_violation(self, nav, zx, zz, r_sig):
        """GNSS displacement vs INS displacement over each window. Returns violated window (s) or None."""
        for H in self.windows:
            old = None
            for rec in reversed(self.hist):
                if self.t - rec[0] >= H - 1e-9:
                    old = rec
                    break
            if old is None:
                continue
            rx = (zx - old[1]) - (nav.ins_dx - old[3])
            rz = (zz - old[2]) - (nav.ins_dz - old[4])
            span = self.t - old[0]
            bias_sd = math.sqrt(max(nav.P[2][2], nav.P[3][3]))
            var = r_sig ** 2 + old[5] ** 2 + (INS_VELOCITY_NOISE * nav.ins_scale) ** 2 * span + (bias_sd * span) ** 2
            var = max(var, 1e-6)
            if (rx * rx + rz * rz) / var > self.disp_gate:
                return H
        return None

    def _snapshot(self, nav):
        if self.t - self._t_snap >= 0.5:
            self._t_snap = self.t
            self.snaps.append((self.t, list(nav.s), [r[:] for r in nav.P], nav.ins_dx, nav.ins_dz))

    def _flag(self, nav, why, window):
        if not self.suspect:
            self.events.append((self.t, f"GNSS-SUSPECT ({why})"))
            if self.first_flag_t is None:
                self.first_flag_t = self.t
        self.suspect = True
        self.suspect_until = self.t + self.hold
        self.ok_streak = 0
        # rollback: snapshot older than the violated window (spoof had not started yet)
        target = self.t - (window + 1.0)
        snap = None
        for sn in self.snaps:
            if sn[0] <= target:
                snap = sn
        if snap is None and self.snaps:
            snap = self.snaps[0]
        if snap is not None:
            _, s, P, ix, iz = snap
            nav.s = list(s)
            nav.P = [r[:] for r in P]
            nav.s[0] += nav.ins_dx - ix           # replay inertial displacement since the snapshot
            nav.s[1] += nav.ins_dz - iz
            self.snaps.clear()

    def sigma_for(self, base_sigma, drone=None):
        rtk = drone is not None and getattr(drone, 'rtk_ok', False) and getattr(drone, 'internet_ok', False)
        return self.rtk_sigma if rtk else base_sigma

    # -- main entry (called by navigation.update_swarm_navigation per GNSS fix) ----------
    def check(self, nav, zx, zz, base_sigma, drone=None):
        self.t = nav.t_total if nav.t_total > 0 else self.t + self.dt
        if self.hist and self.t - self.hist[-1][0] > 1.0:     # GNSS outage gap: old window is meaningless
            self.hist.clear()
            self.snaps.clear()
        r_sig = self.sigma_for(base_sigma, drone)
        rec = (self.t, zx, zz, nav.ins_dx, nav.ins_dz, r_sig)

        if self.suspect:
            consistent = (self._innov_m2(nav, zx, zz, r_sig) <= self.gate
                          and self._disp_violation(nav, zx, zz, r_sig) is None)
            self.hist.append(rec)
            self.rejected += 1
            if self.t < self.suspect_until:
                return False, r_sig
            self.ok_streak = self.ok_streak + 1 if consistent else 0
            if self.ok_streak < self.retrust_n:
                if not consistent:
                    self.suspect_until = self.t + 1.0        # still inconsistent: keep holding
                return False, r_sig
            self.suspect = False
            self.events.append((self.t, "GNSS-TRUSTED-AGAIN"))
            self.hist.clear()
            return True, r_sig

        if self._innov_m2(nav, zx, zz, r_sig) > self.gate:
            self.hist.append(rec)
            self.consec_rej += 1
            self.rejected += 1
            if self.consec_rej >= 3:
                self.consec_rej = 0
                self._flag(nav, "innovation jump", 2.0)
            return False, r_sig
        self.consec_rej = 0

        viol = self._disp_violation(nav, zx, zz, r_sig)
        self.hist.append(rec)
        if viol is not None:
            self.rejected += 1
            self._flag(nav, f"GNSS-vs-INS/VIO displacement mismatch over {viol:.0f}s", viol)
            return False, r_sig
        self.accepted += 1
        self._snapshot(nav)
        return True, r_sig


# ---------------------------------------------------------------------------
# Mode supervisor
# ---------------------------------------------------------------------------
def install(drone, grade='vio', anchor=False, internet=True):
    """Drone ko nav-mode layer do: GNSS guard + sensor grade + internet/RTK flags."""
    nav = ensure_nav(drone)
    g = SENSOR_GRADE[grade] if isinstance(grade, str) else float(grade)
    nav.set_grade(g)
    nav.guard = GNSSGuard()
    drone.internet_ok = internet
    drone.rtk_ok = True
    drone.nav_mode = 'FULL' if internet else 'DEGRADED'
    drone.nav_anchor = anchor
    drone.nav_grade = grade
    return nav


def classify(drone):
    nav = ensure_nav(drone)
    gnss = nav.mode == 'GNSS'
    trusted = nav.guard is None or not nav.guard.suspect
    if gnss and trusted and getattr(drone, 'internet_ok', False) and getattr(drone, 'rtk_ok', False):
        return 'FULL'
    if gnss and trusted:
        return 'DEGRADED'
    return 'DENIED'


class NavModeSupervisor:
    """Har frame update_swarm_navigation() ke BAAD ek baar: mode classify + transition log.
    Mission code ko is se koi lena-dena nahi — mode change mission ko rokta nahi."""
    def __init__(self):
        self.log = []                # [(t, drone_id, old, new)]
        self.counts = {m: 0 for m in MODES}

    def update(self, drones, t):
        self.counts = {m: 0 for m in MODES}
        for d in drones:
            new = classify(d)
            old = getattr(d, 'nav_mode', new)
            if new != old:
                self.log.append((round(t, 2), d.id, old, new))
            d.nav_mode = new
            self.counts[new] += 1
        return self.counts

    @staticmethod
    def sources(drone):
        return SOURCES[getattr(drone, 'nav_mode', 'DEGRADED')]

    @staticmethod
    def hud_line(counts):
        return f"NAV FULL {counts['FULL']} | DEGRADED {counts['DEGRADED']} | DENIED {counts['DENIED']}"
