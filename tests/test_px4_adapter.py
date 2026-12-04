"""px4_adapter.py (MAVLink wiring, fake link) + C++ navigator (cpp/nav_core.hpp) cross-checks."""
import math, os, random, shutil, subprocess, sys
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..')
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)
from fake_mavlink import FakeLink, msg
import px4_adapter as P
import navigation
from ursina import Vec3


def _geo(east, north, lat0=19.0, lon0=72.8):
    return int((lat0 + north / 110574.0) * 1e7), int((lon0 + east / (math.cos(math.radians(lat0)) * 111319.5)) * 1e7)


def _lpn(n, e, d, vn, ve, vd=0.0): return msg('LOCAL_POSITION_NED', x=n, y=e, z=d, vx=vn, vy=ve, vz=vd)
def _gps(east, north, fix=3, eph=10): lat, lon = _geo(east, north); return msg('GPS_RAW_INT', lat=lat, lon=lon, fix_type=fix, eph=eph)


def test_frames_battery_state_and_commands():
    link = FakeLink(); d = P.PX4Drone('d1', link)
    link.push(_lpn(10.0, 5.0, -30.0, 2.0, 1.0), msg('SYS_STATUS', battery_remaining=77), msg('EXTENDED_SYS_STATE', landed_state=2))
    d.move(0.1)
    assert (round(d.position.x, 3), round(d.position.y, 3), round(d.position.z, 3)) == (5.0, 30.0, 10.0)     # NED(N=10,E=5,D=-30) -> sim(E,Up,N)
    assert (d.measured_velocity.x, d.measured_velocity.z) == (1.0, 2.0) and d.battery == 77.0 and d.state == 'flying'
    d.velocity = Vec3(3.0, 0, 4.0); d.move(0.1)
    kind, a = [(k, a) for k, a in link.sent if k == 'set_position_target_local_ned'][-1]
    assert a[3] == P.MAV_FRAME_LOCAL_NED and a[4] == P.TYPE_MASK_VELOCITY_ONLY
    assert (a[8], a[9]) == (4.0, 3.0)                       # vx=North=4, vy=East=3 (NED)
    d.start_rth(); assert d.state == 'rth' and link.sent_of('command_long')[-1][2] == P.MAV_CMD_NAV_RETURN_TO_LAUNCH
    d.configure_failsafes(0); assert link.sent_of('param_set')[-1][2] == b'NAV_DLL_ACT'


def test_gps_spoof_switches_ekf2_to_vision_and_back():
    random.seed(1); navigation.LANDMARKS = []
    link = FakeLink(); d = P.PX4Drone('d2', link); d.state = 'flying'
    x = z = 0.0; dt = 0.1
    for i in range(400):                                      # 40 s honest flight, 3 m/s east
        x += 3.0 * dt
        link.push(_lpn(z, x, -30.0, 0.0, 3.0 + random.gauss(0, 0.02)))
        if i % 1 == 0: link.push(_gps(x + random.gauss(0, 0.1), z + random.gauss(0, 0.1)))
        d.move(dt)
    assert d.fusion_mode == 'GPS' and not d.nav.guard.suspect
    for i in range(300):                                      # spoofer drags the GPS fix away at 1.5 m/s
        x += 3.0 * dt; off = 1.5 * dt * (i + 1)
        link.push(_lpn(z, x, -30.0, 0.0, 3.0 + random.gauss(0, 0.02)), _gps(x + off, z + random.gauss(0, 0.1)))
        d.move(dt)
    assert d.fusion_mode == 'VISION'
    params = [(a[2], P.decode_param(a[3], a[4])) for a in link.sent_of('param_set')]          # INT32 params travel bytewise
    assert (b'EKF2_GPS_CTRL', 0) in params and (b'EKF2_EV_CTRL', 3) in params
    assert link.sent_of('vision_position_estimate')                                  # fused belief fed back to PX4
    assert math.hypot(d.nav.x - x, d.nav.z - z) < 3.0, (d.nav.x - x)             # belief stayed near truth despite spoof


def test_no_gps_fix_type_is_denied_mode():
    link = FakeLink(); d = P.PX4Drone('d3', link); d.state = 'flying'
    link.push(_lpn(0, 0, -30, 0, 1), _gps(0, 0, fix=0)); d.move(0.1)
    assert d.gnss_denied and d.fusion_mode == 'VISION'


# ------------------------------------------------------------------ C++ navigator
def _build_cpp():
    compiler = shutil.which('g++')
    if not compiler:
        return None
    cpp_dir = os.path.abspath(os.path.join(ROOT, 'cpp'))
    make = shutil.which('make')
    if make:
        r = subprocess.run([make, '-C', cpp_dir, '-s'], capture_output=True, text=True)
        if r.returncode:
            raise RuntimeError(f"C++ navigator build failed:\n{r.stdout}\n{r.stderr}")
        return cpp_dir

    suffix = '.exe' if os.name == 'nt' else ''
    flags = ['-O2', '-std=c++17', '-Wall', '-Wextra']
    if os.name == 'nt':
        flags.append('-static')
    source = os.path.join(cpp_dir, 'nav_node_main.cpp')
    targets = (
        ('nav_node', None),
        ('nav_node_civilian', 'SWARMOS_MODE_CIVILIAN'),
        ('nav_node_defence', 'SWARMOS_MODE_DEFENCE'),
    )
    for target, mode in targets:
        cmd = [compiler, *flags]
        if mode:
            cmd.append(f'-D{mode}')
        cmd.extend([source, '-o', os.path.join(cpp_dir, target + suffix)])
        r = subprocess.run(cmd, cwd=cpp_dir, capture_output=True, text=True)
        if r.returncode:
            raise RuntimeError(f"C++ navigator build failed:\n{r.stdout}\n{r.stderr}")
    return cpp_dir


def _drive(binary, script):
    if os.name == 'nt' and not binary.lower().endswith('.exe') and os.path.exists(binary + '.exe'):
        binary += '.exe'
    r = subprocess.run([binary, '0', '0'], input=script + 'Q\n', capture_output=True, text=True, timeout=30)
    return r.stdout.strip().split('\n')


def _scenario(spoof=None, denied_after=None, seed=2, T=60.0, dt=0.1):
    rnd = random.Random(seed); lines = []; x = 0.0
    for i in range(int(T / dt)):
        t = i * dt; x += 3.0 * dt
        lines.append(f"V {3.0 + rnd.gauss(0, 0.06):.5f} {rnd.gauss(0, 0.06):.5f} {dt}")
        if denied_after is not None and t >= denied_after:
            lines.append("N"); continue
        off = 0.0 if spoof is None else (spoof(t) if callable(spoof) else 0.0)
        lines.append(f"G {x + off + rnd.gauss(0, 0.1):.4f} {rnd.gauss(0, 0.1):.4f} 3")
    return "\n".join(lines) + "\n", x


def test_cpp_navigator_builds_and_tracks_truth_without_false_alarms():
    d = _build_cpp()
    if d is None:
        return
    script, x_end = _scenario()
    out = _drive(os.path.join(d, 'nav_node'), script)
    last = [l for l in out if l.startswith('E ')][-1].split()
    assert abs(float(last[1]) - x_end) < 0.3 and last[3] in ('DEGRADED', 'FULL') and last[4] == '0'
    assert not any(l.startswith('E ') and l.split()[4] == '1' for l in out)


def test_cpp_guard_flags_jump_and_dragoff_spoof_and_denied_mode():
    d = _build_cpp()
    if d is None:
        return
    nn = os.path.join(d, 'nav_node')
    jump = _drive(nn, _scenario(spoof=lambda t: 60.0 if t > 20 else 0.0)[0])
    assert any(l.startswith('E ') and l.split()[4] == '1' for l in jump)
    drag = _drive(nn, _scenario(spoof=lambda t: 1.0 * (t - 20) if t > 20 else 0.0)[0])
    es = [l.split() for l in drag if l.startswith('E ')]
    first = next(i for i, e in enumerate(es) if e[4] == '1')
    assert first * 0.1 < 28.0                                                   # flagged within ~8 s of drag-off start
    den = _drive(nn, _scenario(denied_after=20.0)[0])
    assert [l for l in den if l.startswith('E ')][-1].split()[3] == 'DENIED'


def test_cpp_profile_flags_are_compile_time():
    d = _build_cpp()
    if d is None:
        return
    assert _drive(os.path.join(d, 'nav_node_civilian'), '')[0] == 'PROFILE CIVILIAN MAXALT 120'
    assert _drive(os.path.join(d, 'nav_node_defence'), '')[0] == 'PROFILE DEFENCE MAXALT 350'


def test_cpp_process_wrapper_matches_python_estimate_quality():
    d = _build_cpp()
    if d is None:
        return
    link = FakeLink(); drone = P.PX4Drone('c1', link, use_cpp=True); drone.state = 'flying'
    random.seed(3); x = 0.0
    for i in range(300):
        x += 0.3
        link.push(_lpn(0.0, x, -30.0, 0.0, 3.0 + random.gauss(0, 0.05)), _gps(x + random.gauss(0, 0.1), random.gauss(0, 0.1)))
        drone.move(0.1)
    assert abs(drone.cpp.x - x) < 0.5 and drone.cpp.profile.startswith('PROFILE')
    drone.cpp.close()


# ------------------------------------------------------------------ PX4 bring-up order, takeoff AMSL, INT32 params, heartbeat (PX4 behaviour model)
class FakePX4:
    """Minimal PX4 behaviour model over FakeLink: ARM works only after HEARTBEAT was sent; NAV_TAKEOFF climbs to p7 (AMSL, NaN lat/lon = here) and
    leaves OFFBOARD; OFFBOARD is accepted only after >= 5 setpoints streamed AND the vehicle is airborne in HOLD."""
    def __init__(self, link, home_amsl=488.0):
        self.link, self.home, self.i = link, home_amsl, 0
        self.armed, self.mode, self.alt, self.target, self.setpoints = False, 'DISARMED', 0.0, 0.0, 0
        self.log, self.params, self.rejected = [], {}, []

    def step(self, dt):
        for kind, a in self.link.sent[self.i:]:
            self.i += 1
            if kind == 'command_long':
                cmd, p = a[2], a[4:11]
                if cmd == P.MAV_CMD_COMPONENT_ARM_DISARM:
                    self.armed = bool(p[0]); self.mode = 'HOLD' if self.armed else 'DISARMED'; self.log.append('arm')
                elif cmd == P.MAV_CMD_NAV_TAKEOFF and self.armed:
                    self.log.append(('takeoff', p))
                    self.target = (p[6] - self.home) if math.isfinite(p[6]) else self.params.get(b'MIS_TAKEOFF_ALT', 2.5)
                    self.mode, self.setpoints = 'TAKEOFF', 0          # takeoff leaves OFFBOARD
                elif cmd == P.MAV_CMD_DO_SET_MODE:
                    ok = int(p[1]) == P.PX4_CUSTOM_MAIN_MODE_OFFBOARD and self.setpoints >= 5 and self.mode == 'HOLD' and self.alt > 1.0
                    self.log.append('offboard_ok' if ok else 'offboard_REJECTED')
                    if ok: self.mode = 'OFFBOARD'
            elif kind == 'set_position_target_local_ned':
                self.setpoints += 1
            elif kind == 'param_set':
                self.params[a[2]] = P.decode_param(a[3], a[4]) if a[4] == 6 else a[3]
        if self.mode == 'TAKEOFF':
            self.alt = min(self.alt + 3.0 * dt, self.target)
            if self.alt >= self.target: self.mode = 'HOLD'
        main = {'OFFBOARD': 6, 'HOLD': 4, 'TAKEOFF': 4}.get(self.mode, 1)
        self.link.push(msg('HEARTBEAT', autopilot=12, base_mode=(128 if self.armed else 0) | 1, custom_mode=main << 16),
                       _lpn(0, 0, -self.alt, 0, 0),
                       msg('GLOBAL_POSITION_INT', alt=int((self.home + self.alt) * 1000), relative_alt=int(self.alt * 1000)))


def _fly_up(d, link, px4, seconds=60.0, dt=0.1):
    t = 0.0
    while t < seconds and not d.flight_ready and d.phase != 'FAILED':
        px4.step(dt); d.move(dt); t += dt
    return t


def test_bringup_order_is_heartbeat_arm_takeoff_hover_stream_then_offboard():
    link = FakeLink(); px4 = FakePX4(link); d = P.PX4Drone('d1', link, height=30.0)
    d.start_flight()
    _fly_up(d, link, px4)
    assert d.flight_ready and d.state == 'flying' and px4.mode == 'OFFBOARD', (d.phase, d.bringup_error, px4.log)
    kinds = [k if isinstance(k, str) else k[0] for k in px4.log]
    assert kinds == ['arm', 'takeoff', 'offboard_ok']                          # arm -> takeoff -> offboard, offboard never first, never rejected
    p = [l for l in px4.log if isinstance(l, tuple)][0][1]
    assert math.isnan(p[4]) and math.isnan(p[5]) and abs(p[6] - (488.0 + 30.0)) < 1e-6   # lat/lon NaN, p7 = home AMSL + 30 m


def test_old_order_offboard_right_after_arm_is_rejected_by_px4_model():
    link = FakeLink(); px4 = FakePX4(link); d = P.PX4Drone('d1', link)
    d.arm(); d.set_offboard(); px4.step(0.1)
    assert 'offboard_REJECTED' in px4.log and px4.mode != 'OFFBOARD'


def test_takeoff_without_known_home_altitude_uses_mis_takeoff_alt_and_nan_altitude():
    link = FakeLink(); d = P.PX4Drone('d1', link); d.takeoff(25.0)
    pr = link.sent_of('param_set')[-1]
    assert pr[2] == b'MIS_TAKEOFF_ALT' and pr[3] == 25.0 and pr[4] == P.MAV_PARAM_TYPE_REAL32
    assert math.isnan(link.sent_of('command_long')[-1][10])


def test_int32_params_are_sent_bytewise_with_type_6_and_float_params_as_real32():
    link = FakeLink(); d = P.PX4Drone('d1', link)
    d._param('EKF2_EV_CTRL', 3); d._param('NAV_DLL_ACT', 0); d._param('MIS_TAKEOFF_ALT', 12.5)
    (_, _, n1, w1, t1), (_, _, n2, w2, t2), (_, _, n3, w3, t3) = link.sent_of('param_set')
    assert t1 == 6 and w1 != 3.0 and P.decode_param(w1, t1) == 3               # int bits reinterpreted, NOT float(3)
    assert t2 == 6 and P.decode_param(w2, t2) == 0
    assert t3 == 9 and w3 == 12.5
    link.push(msg('PARAM_VALUE', param_id=b'EKF2_EV_CTRL\x00\x00\x00\x00', param_value=w1, param_type=6)); d.poll(0.1)
    assert d.param_confirmed('EKF2_EV_CTRL', 3) and not d.param_confirmed('EKF2_EV_CTRL', 2)


def test_wait_heartbeat_and_arm_refusal_is_reported_not_silent():
    link = FakeLink(); d = P.PX4Drone('d1', link)
    assert d.wait_heartbeat(timeout=0.2, poll_s=0.01) is False                 # nothing yet -> do not pretend we are connected
    link.push(msg('HEARTBEAT', autopilot=8, base_mode=0, custom_mode=0)); assert d.wait_heartbeat(timeout=0.2, poll_s=0.01) is False   # GCS heartbeat ignored
    link.push(msg('HEARTBEAT', autopilot=12, base_mode=0, custom_mode=0)); assert d.wait_heartbeat(timeout=0.2, poll_s=0.01) is True
    d2 = P.PX4Drone('d2', FakeLink()); d2.start_flight(); d2.heartbeat_seen = True
    for _ in range(200): d2.move(0.1)                                           # PX4 never arms
    assert d2.phase == 'FAILED' and 'arming refused' in d2.bringup_error
