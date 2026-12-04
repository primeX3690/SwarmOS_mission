"""
px4_adapter.py — PX4 flight-controller adapter (MAVLink) with SwarmOS navigation wiring   (brief point L)
=========================================================================================================
Tumhari `px4_drone.py` zip mein nahi thi, isliye ye *naya, independent* adapter hai (tumhari file ko overwrite nahi karta).
Duck-typed `Drone` interface deta hai (position / velocity / state / battery / move / reactivate / start_rth / dag) taaki ops.engine
ise simulated drones jaise hi chalaye.

  PX4 -> SwarmOS (telemetry in)
     LOCAL_POSITION_NED        position + EKF velocity  -> NED -> sim frame (x=East, y=Up, z=North);  nav.predict (measured velocity)
     GPS_RAW_INT / GLOBAL_POS  fix_type, lat/lon -> local metres -> GNSS fix to Navigator (guarded by nav_modes.GNSSGuard)
     SYS_STATUS                battery_remaining %
     EXTENDED_SYS_STATE        landed_state -> grounded/takeoff/flying/landing/landed
  SwarmOS -> PX4 (commands out)
     SET_POSITION_TARGET_LOCAL_NED   OFFBOARD velocity setpoint (NED) @ >= 2 Hz (PX4 requirement)
     VISION_POSITION_ESTIMATE        fused belief back to EKF2 in GPS-denied / spoof-suspect state
     COMMAND_LONG                    arm, takeoff, RTL, set OFFBOARD
     PARAM_SET                       EKF2_GPS_CTRL / EKF2_EV_CTRL switching when GNSS is spoofed (names per PX4 >= 1.14 — VERIFY on your version)

Optional C++ navigator: CppNavProcess runs cpp/nav_node (same filter + guard in C++) over a pipe; use `use_cpp=True`.

FLIGHT BRING-UP (PX4-correct order, `start_flight()`): HEARTBEAT -> arm -> takeoff (p5/p6 NaN, p7 = AMSL) -> hold -> stream setpoints >= 1 s -> OFFBOARD.
PARAM_SET: INT32 params are packed bytewise (`encode_param`), floats as REAL32; confirm via `param_confirmed()`.

HONEST STATUS: tested here against a *fake MAVLink link* (tests/fake_mavlink.py) that mimics pymavlink's API — NOT against live PX4
SITL / hardware (not available in this environment). Message field names follow the MAVLink common dialect; first SITL run may
need small tweaks (offboard mode switch timing, param names). Real link: `from pymavlink import mavutil;
link = mavutil.mavlink_connection('udp:127.0.0.1:14540')`.
"""
import math
import subprocess
import math
import os
import struct
import time

from ursina import Vec3

import config
from dag_consensus import ConsensusDAGLedger
from nav_modes import install, classify
from navigation import nav_pos
from px4_nav_bridge import PX4NavBridge, sim_from_ned, ned_from_sim

MAV_FRAME_LOCAL_NED = 1
TYPE_MASK_VELOCITY_ONLY = 0b0000111111000111       # ignore pos(3) acc(3) force, yaw, yaw-rate; use vel(3)
MAV_CMD_NAV_RETURN_TO_LAUNCH = 20
MAV_CMD_NAV_TAKEOFF = 22
MAV_CMD_DO_SET_MODE = 176
MAV_CMD_COMPONENT_ARM_DISARM = 400
PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6
MAV_PARAM_TYPE_INT32, MAV_PARAM_TYPE_REAL32 = 6, 9
MAV_AUTOPILOT_PX4, MAV_AUTOPILOT_INVALID = 12, 8          # INVALID = a GCS heartbeat, ignored
PX4_INT_PARAMS = frozenset({'NAV_DLL_ACT', 'EKF2_GPS_CTRL', 'EKF2_EV_CTRL'})   # INT32 in PX4; everything else we set is REAL32


def encode_param(name, value, ptype=None):
    """PX4 packs INT32 parameters BYTEWISE into the float field of PARAM_SET (int bits reinterpreted as a float); pymavlink does not do it
    for you. Sending float(3) with type 9 to an INT32 param is rejected / corrupts it. -> (wire_float, mav_param_type)."""
    ptype = ptype or (MAV_PARAM_TYPE_INT32 if name in PX4_INT_PARAMS else MAV_PARAM_TYPE_REAL32)
    if ptype == MAV_PARAM_TYPE_INT32:
        return struct.unpack('<f', struct.pack('<i', int(value)))[0], ptype
    return float(value), ptype


def decode_param(wire, ptype):
    """Inverse of encode_param for PARAM_VALUE echoes."""
    if ptype == MAV_PARAM_TYPE_INT32:
        return struct.unpack('<i', struct.pack('<f', wire))[0]
    return wire

LANDED_STATE = {0: None, 1: 'landed', 2: 'flying', 3: 'takeoff', 4: 'landing'}   # MAV_LANDED_STATE: UNDEFINED, ON_GROUND, IN_AIR, TAKEOFF, LANDING


def _local_from_geo(lat7, lon7, origin):
    lat, lon = lat7 / 1e7, lon7 / 1e7
    if origin[0] is None:
        origin[0], origin[1] = lat, lon
    east = (lon - origin[1]) * math.cos(math.radians(origin[0])) * 111319.5
    north = (lat - origin[0]) * 110574.0
    return east, north


class CppNavProcess:
    """C++ navigator (cpp/nav_node) behind a pipe. Same API subset as PX4NavBridge."""
    def __init__(self, x=0.0, z=0.0, binary=None):
        binary = binary or os.path.join(os.path.dirname(os.path.abspath(__file__)), 'cpp', 'nav_node')
        if os.name == 'nt' and not binary.lower().endswith('.exe') and os.path.exists(binary + '.exe'):
            binary += '.exe'
        if not os.path.exists(binary):
            raise FileNotFoundError(f"C++ navigator not built: {binary}. Run `python tools/check_cpp.py` (it prints the exact build command for this OS), "
                                    "or use the default Python navigator (use_cpp=False).")
        self.p = subprocess.Popen([binary, str(x), str(z)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
        self.profile = self.p.stdout.readline().strip()
        self.x, self.z, self.mode, self.suspect = x, z, 'DENIED', False

    def _send(self, line):
        self.p.stdin.write(line + '\n')
        self.p.stdin.flush()

    def on_velocity(self, vx, vz, dt):
        self._send(f"V {vx} {vz} {dt}")
        _, x, z, mode, sus = self.p.stdout.readline().split()
        self.x, self.z, self.mode, self.suspect = float(x), float(z), mode, sus == '1'

    def on_gps(self, x, z, fix_type): self._send(f"G {x} {z} {fix_type}")
    def on_gps_lost(self): self._send("N")
    def on_landmark(self, x, z, sigma): self._send(f"L {x} {z} {sigma}")
    def set_internet(self, v): self._send(f"I {int(v)}")
    def set_rtk(self, v): self._send(f"R {int(v)}")

    def close(self):
        try:
            self._send("Q"); self.p.wait(timeout=2)
        except Exception:
            self.p.kill()


class PX4Drone:
    def __init__(self, drone_id, link, target_system=1, target_component=1, height=30.0, use_cpp=False, grade='vio'):
        self.id = drone_id
        self.link, self.ts, self.tc = link, target_system, target_component
        self.position = Vec3(0, 0.3, 0)
        self.velocity = Vec3(0, 0, 0)                  # COMMAND velocity written by ops.engine
        self.measured_velocity = Vec3(0, 0, 0)         # EKF velocity from PX4 telemetry
        self.target_flight_height = height
        self.home_position = Vec3(0, height, 0)
        self.estimated_position = Vec3(0, height, 0)
        self.battery = 100.0
        self.state = 'grounded'
        self.dag = ConsensusDAGLedger(owner_id=drone_id)
        self.mission_data = {'target': None, 'status': 'active'}
        self.compromised = False
        self.gnss_denied = False
        self.nav_error = 0.0
        self.nav_sigma = 0.0
        self._origin = [None, None]
        self._t = 0.0
        self._last_pos_t = None
        self.fusion_mode = 'GPS'                 # what we told PX4 EKF2 to fuse: 'GPS' | 'VISION'
        self.cpp = CppNavProcess() if use_cpp else None
        if not use_cpp:
            self.navb = PX4NavBridge(self)
            install(self, grade=grade, internet=False)        # real RTK/internet state comes from telemetry/engine, never assumed
            self.rtk_ok = False
            self.nav.guard = self.nav.guard      # GNSSGuard installed by nav_modes.install
        self.sent = 0
        self.heartbeat_seen, self.armed, self.custom_mode, self.offboard_active = False, False, 0, False
        self.home_amsl = None                          # PX4 home altitude AMSL (m) = GLOBAL_POSITION_INT.alt - relative_alt
        self.params_ack = {}                           # PARAM_VALUE echoes (decoded) -> verify with param_confirmed()
        self.phase, self.bringup_error, self._phase_t, self._stream_n, self._last_cmd_t = 'IDLE', None, 0.0, 0, -1e9

    # ------------------------------------------------------------------ telemetry in
    def poll(self, dt):
        self._t += dt
        while True:
            m = self.link.recv_match(blocking=False)
            if m is None:
                break
            t = m.get_type()
            if t == 'LOCAL_POSITION_NED':
                p = sim_from_ned(m.x, m.y, m.z)
                self.position = Vec3(p.x, max(p.y, 0.3), p.z)
                self.measured_velocity = Vec3(m.vy, -m.vz, m.vx)   # NED (vx=N, vy=E, vz=D) -> sim (E, Up, N); self.velocity = COMMAND slot (ops engine)
                if self.cpp:
                    self.cpp.on_velocity(m.vy, m.vx, max(dt, 1e-3))
                elif dt > 0:
                    self.navb.on_velocity(m.vy, m.vx, dt)
            elif t == 'GPS_RAW_INT':
                east, north = _local_from_geo(m.lat, m.lon, self._origin)
                eph = (m.eph / 100.0) if getattr(m, 'eph', 65535) != 65535 else None
                if self.cpp:
                    self.cpp.on_gps(east, north, m.fix_type)
                else:
                    self._gps_fix(east, north, m.fix_type, eph)
            elif t == 'HEARTBEAT':
                if getattr(m, 'autopilot', MAV_AUTOPILOT_PX4) != MAV_AUTOPILOT_INVALID:
                    self.heartbeat_seen = True
                    self.armed = bool(getattr(m, 'base_mode', 0) & 128)                      # MAV_MODE_FLAG_SAFETY_ARMED
                    self.custom_mode = getattr(m, 'custom_mode', 0)
                    self.offboard_active = ((self.custom_mode >> 16) & 0xFF) == PX4_CUSTOM_MAIN_MODE_OFFBOARD   # PX4: main mode in bits 16-23
            elif t == 'GLOBAL_POSITION_INT':
                self.home_amsl = (m.alt - m.relative_alt) / 1000.0
            elif t == 'PARAM_VALUE':
                pid = m.param_id.decode(errors='ignore') if isinstance(m.param_id, (bytes, bytearray)) else str(m.param_id)
                self.params_ack[pid.rstrip('\x00')] = decode_param(m.param_value, m.param_type)
            elif t == 'SYS_STATUS':
                if m.battery_remaining >= 0:
                    self.battery = float(m.battery_remaining)
            elif t == 'EXTENDED_SYS_STATE':
                s = LANDED_STATE.get(m.landed_state)
                if s:
                    self.state = s if not (s == 'flying' and self.state == 'rth') else 'rth'
        self._update_fusion_mode()

    def _gps_fix(self, east, north, fix_type, eph):
        nav = self.nav
        if fix_type < self.navb.gps_min_fix:
            self.gnss_denied = True
            nav.mode = 'DEAD-RECKONING'
            return
        self.gnss_denied = False
        self.rtk_ok = fix_type == 6                       # MAVLink GPS_FIX_TYPE_RTK_FIXED
        nav.mode = 'GNSS'
        ok, sig = nav.guard.check(nav, east, north, max(eph or 0.0, config.GNSS_NOISE_SIGMA), self)
        if ok:
            nav.position_fix(east, north, sig)
            nav.anchor_age = 0.0
        self.estimated_position = Vec3(nav.x, self.position.y, nav.z)

    def _update_fusion_mode(self):
        """GNSS suspect/denied => stop EKF2 from fusing GPS, feed VISION_POSITION_ESTIMATE; trusted again => revert."""
        suspect = (self.cpp.suspect if self.cpp else (self.nav.guard.suspect)) or self.gnss_denied
        want = 'VISION' if suspect else 'GPS'
        if want != self.fusion_mode:
            self.fusion_mode = want
            gps_ctrl, ev_ctrl = (0, 3) if want == 'VISION' else (7, 0)      # bitmasks: GPS(hpos,vpos,vel) / EV(hpos,vpos)
            self._param('EKF2_GPS_CTRL', gps_ctrl)
            self._param('EKF2_EV_CTRL', ev_ctrl)
        if self.fusion_mode == 'VISION':
            self.send_vision_estimate()

    # ------------------------------------------------------------------ commands out
    def _param(self, name, value, ptype=None):
        wire, ptype = encode_param(name, value, ptype)
        self.link.mav.param_set_send(self.ts, self.tc, name.encode(), wire, ptype)
        self.sent += 1

    def param_confirmed(self, name, value):
        """True once PX4 echoed PARAM_VALUE with the value we set (call poll()/move() so echoes are read). Check this in the first SITL run."""
        return self.params_ack.get(name) == (int(value) if name in PX4_INT_PARAMS else value)

    def wait_heartbeat(self, timeout=10.0, poll_s=0.05):
        """Block until PX4's HEARTBEAT arrives (commands sent before it are dropped); learns target system/component from it."""
        if hasattr(self.link, 'wait_heartbeat'):
            m = self.link.wait_heartbeat(timeout=timeout)
            if m is not None and getattr(m, 'autopilot', MAV_AUTOPILOT_PX4) != MAV_AUTOPILOT_INVALID:
                self.heartbeat_seen = True
                self.ts, self.tc = m.get_srcSystem(), m.get_srcComponent()               # PX4 multi-instance: sysid = instance + 1
            return self.heartbeat_seen
        t0 = time.monotonic()
        while not self.heartbeat_seen and time.monotonic() - t0 < timeout:
            self.poll(0.0)
            time.sleep(poll_s)
        return self.heartbeat_seen

    def _cmd(self, cmd, *p):
        p = list(p) + [0] * (7 - len(p))
        self.link.mav.command_long_send(self.ts, self.tc, cmd, 0, *p)
        self.sent += 1

    def send_vision_estimate(self):
        if self.cpp:
            bx, bz = self.cpp.x, self.cpp.z
        else:
            e = nav_pos(self)
            bx, bz = e.x, e.z
        n, e_, d = ned_from_sim(Vec3(bx, self.position.y, bz))
        self.link.mav.vision_position_estimate_send(int(self._t * 1e6), n, e_, d, 0.0, 0.0, 0.0)
        self.sent += 1

    def send_velocity(self, vx_east, vz_north, vy_up=0.0):
        self.link.mav.set_position_target_local_ned_send(
            int(self._t * 1e3), self.ts, self.tc, MAV_FRAME_LOCAL_NED, TYPE_MASK_VELOCITY_ONLY,
            0, 0, 0, vz_north, vx_east, -vy_up, 0, 0, 0, 0, 0)
        self.sent += 1

    def arm(self): self._cmd(MAV_CMD_COMPONENT_ARM_DISARM, 1)
    def takeoff(self, height=None):
        """MAV_CMD_NAV_TAKEOFF as PX4 reads it: p5/p6 (lat/lon) = NaN -> 'here', p4 yaw = NaN -> current heading, p7 = altitude AMSL (NOT relative).
        If PX4's home altitude is not known yet (no GLOBAL_POSITION_INT), p7 = NaN and MIS_TAKEOFF_ALT (relative) carries the height."""
        h = height or self.target_flight_height
        nan = float('nan')
        if self.home_amsl is not None:
            alt = self.home_amsl + h
        else:
            self._param('MIS_TAKEOFF_ALT', h, MAV_PARAM_TYPE_REAL32)
            alt = nan
        self._cmd(MAV_CMD_NAV_TAKEOFF, nan, 0, 0, nan, nan, nan, alt)
    def set_offboard(self): self._cmd(MAV_CMD_DO_SET_MODE, 1, PX4_CUSTOM_MAIN_MODE_OFFBOARD)

    # ------------------------------------------------------------------ flight bring-up (PX4-correct order)
    # wait HEARTBEAT -> arm -> takeoff -> reach altitude (PX4 holds) -> stream zero-velocity setpoints (>= 1 s) -> THEN switch to OFFBOARD.
    # OFFBOARD is refused unless setpoints are already streaming, and a takeoff command leaves OFFBOARD, so offboard can never come first.
    def start_flight(self, height=None):
        if height:
            self.target_flight_height = height
        self.phase, self.bringup_error, self._phase_t, self._stream_n, self._last_cmd_t = 'WAIT_HB', None, 0.0, 0, -1e9

    @property
    def flight_ready(self):
        return self.phase == 'DONE'

    def _goto(self, phase):
        self.phase, self._phase_t, self._last_cmd_t = phase, 0.0, -1e9
        if phase == 'CLIMB':
            self.takeoff()

    def _fail(self, why):
        self.phase, self.bringup_error = 'FAILED', why

    def _every(self, period):
        if self._t - self._last_cmd_t >= period:
            self._last_cmd_t = self._t
            return True
        return False

    def _bringup_tick(self, dt):
        ph = self.phase
        if ph in ('IDLE', 'DONE', 'FAILED'):
            return
        self._phase_t += dt
        if ph == 'WAIT_HB':
            if self.heartbeat_seen:
                self._goto('ARM')
            elif self._phase_t > 10.0:
                self._fail('no HEARTBEAT from PX4 (wrong port, PX4 not running, or only a GCS heartbeat seen)')
        elif ph == 'ARM':
            if self.armed:
                self._goto('CLIMB')
            elif self._phase_t > 15.0:
                self._fail('arming refused (check PX4 pre-arm messages: GPS lock, calibration, safety)')
            elif self._every(1.0):
                self.arm()
        elif ph == 'CLIMB':
            if self.position.y >= 0.9 * self.target_flight_height:
                self._goto('STREAM')
            elif self._phase_t > 60.0:
                self._fail('takeoff altitude not reached in 60 s (check p7 AMSL handling / MIS_TAKEOFF_ALT)')
        elif ph in ('STREAM', 'OFFBOARD'):
            self.send_velocity(0.0, 0.0, 0.0)                                   # hover setpoint stream, every tick (PX4 needs >= 2 Hz)
            self._stream_n += 1
            if ph == 'STREAM' and self._phase_t >= 1.0 and self._stream_n >= 10:
                self._goto('OFFBOARD')
            elif ph == 'OFFBOARD':
                if self.offboard_active:
                    self.phase, self.state = 'DONE', 'flying'
                elif self._phase_t > 10.0:
                    self._fail('PX4 did not enter OFFBOARD (check COM_OF_LOSS_T / setpoint rate / mode-switch logs)')
                elif self._every(1.0):
                    self.set_offboard()

    def reactivate(self):
        if self.state in ('landed', 'landing') and self.battery > config.BATTERY_LOW_THRESHOLD:
            self.start_flight()
            self.state = 'takeoff'
            return True
        return False

    def start_rth(self):
        if self.state == 'flying':
            self._cmd(MAV_CMD_NAV_RETURN_TO_LAUNCH)
            self.state = 'rth'

    def configure_failsafes(self, data_link_loss_action=0):
        """SwarmOS autonomy: ground-link loss must NOT trigger PX4 RTL/land (fire-and-forget mission continues).
        NAV_DLL_ACT: 0 = disabled. RC-loss failsafe (NAV_RCL_ACT) is left untouched on purpose — keep a manual safety path."""
        self._param('NAV_DLL_ACT', data_link_loss_action)

    # duck-typed Drone.move(): called every tick by the ops loop
    def move(self, dt, wind_force=None):
        self.poll(dt)
        self._bringup_tick(dt)
        if self.state in ('flying', 'rth') and self.state != 'rth' and self.phase in ('IDLE', 'DONE'):
            climb = max(-2.0, min(2.0, 0.5 * (self.target_flight_height - self.position.y)))
            self.send_velocity(self.velocity.x, self.velocity.z, climb)       # OFFBOARD stream (>= 2 Hz) — call move() at >= 10 Hz
