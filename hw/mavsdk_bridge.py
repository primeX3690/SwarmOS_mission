"""
hw/mavsdk_bridge.py — SwarmOS planner  ->  real PX4 / ArduPilot flight controller (MAVSDK-Python)
================================================================================================
Where it sits:   boids.py / ops engine / sector plugin  --(sim-frame velocity, x=East y=Up z=North)-->  FlightBridge  -->  MavsdkBackend  -->  PX4
                 PX4 telemetry + px4_nav_bridge.PX4NavBridge belief  <--  FlightBridge  (and VISION_POSITION_ESTIMATE back to PX4 when GPS is bad)

What it does
  * takeoff / velocity setpoints (offboard NED) / hold / RTL / land  — nothing else. There is NO weapon, terminal-guidance or
    proportional-navigation intercept logic in this repo; the bridge only flies the planner's safe velocity commands.
  * SAFETY LAYER (cannot be bypassed by the planner): geofence radius + altitude band, horizontal/vertical speed clamp, setpoint watchdog
    (planner silent > hold_after_s -> HOLD, > rtl_after_s -> RTL), battery failsafe (<= rth_pct RTL, <= land_pct LAND), low-GPS -> feed
    VISION_POSITION_ESTIMATE from PX4NavBridge so EKF2 keeps a position (set EKF2_EV_CTRL, EKF2_HGT_REF per PX4 docs).
  * Frame conversion: sim (E, Up, N)  <->  PX4 NED  (px4_nav_bridge.ned_from_sim / sim_from_ned).

Backends:  DryRunBackend (tests / laptops: records commands + tiny kinematic model)  |  MavsdkBackend (needs `pip install mavsdk`;
           PX4 SITL: `make px4_sitl gz_x500` then address 'udpin://0.0.0.0:14540'; hardware: 'serial:///dev/ttyTHS1:921600' on Jetson).
"""
import asyncio
import math
import threading
import time
from dataclasses import dataclass, field

from px4_nav_bridge import ned_from_sim, sim_from_ned


@dataclass
class Limits:
    geofence_radius_m: float = 150.0
    min_alt_m: float = 2.0
    max_alt_m: float = 120.0
    max_hspeed: float = 8.0
    max_vspeed: float = 2.5
    hold_after_s: float = 0.6
    rtl_after_s: float = 5.0
    rth_pct: float = 25.0
    land_pct: float = 12.0


@dataclass
class Telemetry:
    n: float = 0.0
    e: float = 0.0
    d: float = 0.0
    vn: float = 0.0
    ve: float = 0.0
    vd: float = 0.0
    battery_pct: float = 100.0
    gps_fix: int = 3
    armed: bool = False
    in_air: bool = False
    mode: str = 'IDLE'


class DryRunBackend:
    """Records every command and integrates a simple vehicle so tests can check what the autopilot WOULD do."""
    def __init__(self):
        self.log, self.tel, self._vel, self._target_alt = [], Telemetry(), (0.0, 0.0, 0.0), 0.0
        self.vision = []

    def _rec(self, *a):
        self.log.append(a)

    def connect(self):
        self._rec('connect')

    def arm(self):
        self.tel.armed = True; self._rec('arm')

    def takeoff(self, alt_m):
        self._rec('takeoff', alt_m); self.tel.in_air = True; self.tel.mode = 'TAKEOFF'; self._target_alt = alt_m

    def start_offboard(self):
        self._rec('offboard_start'); self.tel.mode = 'OFFBOARD'

    def set_velocity_ned(self, vn, ve, vd, yaw_deg=0.0):
        self._rec('vel', round(vn, 3), round(ve, 3), round(vd, 3)); self._vel = (vn, ve, vd)

    def hold(self):
        self._rec('hold'); self.tel.mode = 'HOLD'; self._vel = (0.0, 0.0, 0.0)

    def rtl(self):
        self._rec('rtl'); self.tel.mode = 'RTL'

    def land(self):
        self._rec('land'); self.tel.mode = 'LAND'

    def send_vision_estimate(self, t_us, n, e, d, yaw):
        self.vision.append((t_us, n, e, d, yaw))

    def telemetry(self):
        return self.tel

    def advance(self, dt):                                  # tiny kinematic model for tests
        t = self.tel
        if t.mode == 'TAKEOFF':
            t.d = max(-self._target_alt, t.d - 2.0 * dt); t.vd = -2.0 if t.d > -self._target_alt else 0.0
            if t.d <= -self._target_alt + 1e-6:
                t.mode = 'HOLD'
        elif t.mode == 'OFFBOARD':
            t.vn, t.ve, t.vd = self._vel
            t.n += t.vn * dt; t.e += t.ve * dt; t.d += t.vd * dt
        elif t.mode in ('HOLD', 'RTL', 'LAND'):
            t.vn = t.ve = t.vd = 0.0
            if t.mode == 'LAND':
                t.d = min(0.0, t.d + 0.8 * dt)
                if t.d >= 0.0:
                    t.in_air = False; t.armed = False


class MavsdkBackend:
    """Thin synchronous wrapper over mavsdk.System (async) running its own event loop thread."""
    def __init__(self, address='udpin://0.0.0.0:14540'):
        try:
            from mavsdk import System   # noqa: F401
        except ImportError as e:
            raise RuntimeError("pip install mavsdk  (MAVSDK-Python) to use MavsdkBackend") from e
        self.address, self.tel = address, Telemetry()
        self._loop = asyncio.new_event_loop()
        self._thr = threading.Thread(target=self._loop.run_forever, daemon=True)
        self._thr.start()
        self.sys = None

    def _run(self, coro, timeout=10.0):
        return asyncio.run_coroutine_threadsafe(coro, self._loop).result(timeout)

    def connect(self):
        from mavsdk import System

        async def go():
            self.sys = System()
            await self.sys.connect(system_address=self.address)
            async for st in self.sys.core.connection_state():
                if st.is_connected:
                    break
            asyncio.ensure_future(self._pv()); asyncio.ensure_future(self._bat()); asyncio.ensure_future(self._gps()); asyncio.ensure_future(self._air())
        self._run(go(), 30.0)

    async def _pv(self):
        async for p in self.sys.telemetry.position_velocity_ned():
            self.tel.n, self.tel.e, self.tel.d = p.position.north_m, p.position.east_m, p.position.down_m
            self.tel.vn, self.tel.ve, self.tel.vd = p.velocity.north_m_s, p.velocity.east_m_s, p.velocity.down_m_s

    async def _bat(self):
        async for b in self.sys.telemetry.battery():
            self.tel.battery_pct = (b.remaining_percent * 100.0) if b.remaining_percent <= 1.0 else b.remaining_percent

    async def _gps(self):
        async for g in self.sys.telemetry.gps_info():
            self.tel.gps_fix = int(g.fix_type.value)

    async def _air(self):
        async for a in self.sys.telemetry.in_air():
            self.tel.in_air = bool(a)

    def arm(self):
        self._run(self.sys.action.arm())

    def takeoff(self, alt_m):
        async def go():
            await self.sys.action.set_takeoff_altitude(float(alt_m))
            await self.sys.action.takeoff()
        self._run(go())

    def start_offboard(self):
        from mavsdk.offboard import VelocityNedYaw

        async def go():
            await self.sys.offboard.set_velocity_ned(VelocityNedYaw(0.0, 0.0, 0.0, 0.0))
            await self.sys.offboard.start()
        self._run(go())

    def set_velocity_ned(self, vn, ve, vd, yaw_deg=0.0):
        from mavsdk.offboard import VelocityNedYaw
        self._run(self.sys.offboard.set_velocity_ned(VelocityNedYaw(float(vn), float(ve), float(vd), float(yaw_deg))), 1.0)

    def hold(self):
        self._run(self.sys.action.hold())

    def rtl(self):
        self._run(self.sys.action.return_to_launch())

    def land(self):
        self._run(self.sys.action.land())

    def send_vision_estimate(self, t_us, n, e, d, yaw):
        from mavsdk.mocap import VisionPositionEstimate, PositionBody, AngleBody, Covariance
        cov = Covariance([float('nan')])
        self._run(self.sys.mocap.set_vision_position_estimate(VisionPositionEstimate(
            int(t_us), PositionBody(float(n), float(e), float(d)), AngleBody(0.0, 0.0, float(yaw)), cov)), 1.0)

    def telemetry(self):
        return self.tel


class FlightBridge:
    def __init__(self, backend, limits=None, home_ned=(0.0, 0.0), clock=time.monotonic):
        self.b, self.lim, self.clock = backend, limits or Limits(), clock
        self.home = home_ned
        self.last_cmd_t = clock()
        self.state = 'IDLE'            # IDLE | TAKEOFF | FLYING | HOLD | RTL | LAND
        self.events = []
        self.nav_bridge = None         # px4_nav_bridge.PX4NavBridge (optional)

    def _ev(self, s):
        self.events.append((round(self.clock(), 3), s))

    # ------------------------------------------------------------------ lifecycle
    def start(self, takeoff_alt_m):
        alt = max(self.lim.min_alt_m, min(takeoff_alt_m, self.lim.max_alt_m))
        self.b.connect(); self.b.arm(); self.b.takeoff(alt)
        self.state = 'TAKEOFF'; self._ev(f"takeoff {alt:.1f} m")
        self.last_cmd_t = self.clock()
        return alt

    def begin_offboard(self):
        self.b.start_offboard(); self.state = 'FLYING'; self.last_cmd_t = self.clock()

    # ------------------------------------------------------------------ planner -> autopilot
    def command_sim_velocity(self, vx_e, vy_up, vz_n, yaw_deg=0.0):
        """Planner velocity in SIM frame (E, Up, N). Returns the NED command actually sent (after safety clamps)."""
        if self.state == 'HOLD':                           # planner is back after a watchdog HOLD -> resume offboard
            self.b.start_offboard(); self.state = 'FLYING'; self._ev('planner back -> resume offboard')
        if self.state not in ('FLYING',):
            return None
        t = self.b.telemetry()
        vn, ve, vd = vz_n, vx_e, -vy_up
        h = math.hypot(vn, ve)
        if h > self.lim.max_hspeed:
            vn, ve = vn * self.lim.max_hspeed / h, ve * self.lim.max_hspeed / h
        vd = max(-self.lim.max_vspeed, min(self.lim.max_vspeed, vd))
        alt = -t.d                                         # altitude band
        if alt >= self.lim.max_alt_m and vd < 0:
            vd = 0.0
        if alt <= self.lim.min_alt_m and vd > 0:
            vd = 0.0
        dn, de = t.n - self.home[0], t.e - self.home[1]    # geofence: outside radius only inward motion is allowed
        r = math.hypot(dn, de)
        if r >= self.lim.geofence_radius_m:
            inward = -(vn * dn + ve * de) / max(r, 1e-6)
            if inward < 0:                                 # still moving outward: strip the outward component
                k = (vn * dn + ve * de) / max(r * r, 1e-6)
                vn, ve = vn - k * dn, ve - k * de
            self._ev('geofence: outward motion clamped')
        self.b.set_velocity_ned(vn, ve, vd, yaw_deg)
        self.last_cmd_t = self.clock()
        return (vn, ve, vd)

    def command_drone(self, drone):
        """Convenience for the sim Drone / planner object (uses drone.velocity)."""
        v = drone.velocity
        return self.command_sim_velocity(v.x, v.y, v.z)

    # ------------------------------------------------------------------ supervision (call at >= 5 Hz)
    def supervise(self):
        t, now = self.b.telemetry(), self.clock()
        if self.state in ('RTL', 'LAND', 'IDLE'):
            return self.state
        if t.battery_pct <= self.lim.land_pct:
            self.b.land(); self.state = 'LAND'; self._ev(f"battery {t.battery_pct:.0f}% -> LAND")
        elif t.battery_pct <= self.lim.rth_pct:
            self.b.rtl(); self.state = 'RTL'; self._ev(f"battery {t.battery_pct:.0f}% -> RTL")
        elif self.state == 'FLYING':
            silent = now - self.last_cmd_t
            if silent > self.lim.rtl_after_s:
                self.b.rtl(); self.state = 'RTL'; self._ev(f"planner silent {silent:.1f}s -> RTL")
            elif silent > self.lim.hold_after_s:
                self.b.hold(); self.state = 'HOLD'; self._ev(f"planner silent {silent:.1f}s -> HOLD")
        elif self.state == 'HOLD' and now - self.last_cmd_t > self.lim.rtl_after_s:
            self.b.rtl(); self.state = 'RTL'; self._ev('hold timeout -> RTL')
        elif self.state == 'TAKEOFF' and t.mode == 'HOLD':
            self.begin_offboard()
        return self.state

    # ------------------------------------------------------------------ GNSS-denied: give PX4's EKF the navigator's belief
    def attach_nav(self, px4_nav_bridge):
        self.nav_bridge = px4_nav_bridge

    def feed_navigation(self, dt, yaw=0.0):
        """Measured velocity+GPS -> PX4NavBridge; when GPS fix < 3D push VISION_POSITION_ESTIMATE back to the autopilot."""
        t = self.b.telemetry()
        if self.nav_bridge is None:
            return
        pos_sim = sim_from_ned(t.n, t.e, t.d)
        vel_sim = sim_from_ned(t.vn, t.ve, t.vd)
        self.nav_bridge.drone.position = pos_sim if hasattr(self.nav_bridge.drone, 'position') else None
        self.nav_bridge.on_velocity(vel_sim.x, vel_sim.z, dt)
        self.nav_bridge.on_gps(pos_sim.x, pos_sim.z, t.gps_fix)
        if t.gps_fix < 3:
            self.b.send_vision_estimate(int(time.time() * 1e6), *ned_from_sim(self.nav_bridge.estimate()), yaw)
