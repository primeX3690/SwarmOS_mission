"""hw/: MAVSDK flight bridge (dry-run backend), onboard vision (optical flow + detector fallback)."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import numpy as np
from types import SimpleNamespace
from ursina import Vec3
from hw.mavsdk_bridge import FlightBridge, DryRunBackend, Limits, MavsdkBackend
from hw.vision import OpticalFlowOdometry, MotionDetector, make_detector, frame_to_payload
from px4_nav_bridge import PX4NavBridge


class Clock:
    def __init__(self): self.t = 0.0
    def __call__(self): return self.t


def _up(fb, be, clk, alt=10.0):
    fb.start(alt)
    for _ in range(200):
        be.advance(0.1); clk.t += 0.1; fb.supervise()
        if fb.state == 'FLYING':
            break
    assert fb.state == 'FLYING', (fb.state, fb.events)


def test_flight_bridge_takeoff_frame_conversion_and_speed_clamp():
    be, clk = DryRunBackend(), Clock()
    fb = FlightBridge(be, Limits(max_hspeed=5.0), clock=clk)
    _up(fb, be, clk)
    sent = fb.command_sim_velocity(3.0, 0.0, 4.0)                    # East 3, North 4  ->  NED (vn=4, ve=3)
    assert sent == (4.0, 3.0, 0.0)
    sent = fb.command_sim_velocity(30.0, 0.0, 40.0)                  # clamped to 5 m/s horizontal, direction kept
    assert abs((sent[0] ** 2 + sent[1] ** 2) ** 0.5 - 5.0) < 1e-6 and abs(sent[0] / sent[1] - 4 / 3) < 1e-6
    sent = fb.command_sim_velocity(0, 9.0, 0)                        # climb command 9 m/s up -> vd = -2.5
    assert sent[2] == -2.5
    assert 'takeoff' in [x[0] for x in be.log] and 'offboard_start' in [x[0] for x in be.log]


def test_geofence_and_altitude_band_cannot_be_exceeded_by_planner():
    be, clk = DryRunBackend(), Clock()
    fb = FlightBridge(be, Limits(geofence_radius_m=50.0, max_alt_m=12.0), clock=clk)
    _up(fb, be, clk, alt=11.0)
    for _ in range(400):                                             # planner keeps pushing north + up
        fb.command_sim_velocity(0.0, 2.0, 6.0)
        be.advance(0.1); clk.t += 0.1; fb.supervise()
    t = be.telemetry()
    assert (t.n ** 2 + t.e ** 2) ** 0.5 <= 50.0 + 2.0, (t.n, t.e)
    assert -t.d <= 12.5, t.d


def test_watchdog_hold_rtl_and_battery_failsafes():
    be, clk = DryRunBackend(), Clock()
    fb = FlightBridge(be, Limits(hold_after_s=0.5, rtl_after_s=3.0), clock=clk)
    _up(fb, be, clk)
    fb.command_sim_velocity(1, 0, 1)
    clk.t += 0.8; assert fb.supervise() == 'HOLD'                    # planner went silent
    assert fb.command_sim_velocity(1, 0, 1) is not None and fb.state == 'FLYING'      # planner returns in time -> offboard resumes
    clk.t += 0.8; assert fb.supervise() == 'HOLD'
    clk.t += 3.0; assert fb.supervise() == 'RTL'
    be2, clk2 = DryRunBackend(), Clock()
    fb2 = FlightBridge(be2, Limits(rth_pct=25, land_pct=12), clock=clk2)
    _up(fb2, be2, clk2)
    be2.tel.battery_pct = 20; assert fb2.supervise() == 'RTL'
    be3, clk3 = DryRunBackend(), Clock()
    fb3 = FlightBridge(be3, Limits(), clock=clk3); _up(fb3, be3, clk3)
    be3.tel.battery_pct = 8; assert fb3.supervise() == 'LAND'


def test_gps_loss_feeds_vision_position_estimate_back_to_autopilot():
    be, clk = DryRunBackend(), Clock()
    fb = FlightBridge(be, clock=clk)
    _up(fb, be, clk)
    proxy = SimpleNamespace(position=Vec3(0, 10, 0), state='flying', gnss_denied=False, estimated_position=None, nav=None, nav_sigma=0.0)
    fb.attach_nav(PX4NavBridge(proxy))
    be.tel.gps_fix = 3; fb.feed_navigation(0.1)
    assert not be.vision                                             # healthy GPS: nothing injected
    be.tel.gps_fix = 0
    be.tel.vn = 2.0; be.tel.n = 5.0
    for _ in range(5):
        fb.feed_navigation(0.1)
    assert len(be.vision) == 5 and be.vision[-1][1] is not None      # NED estimate sent to PX4 (VISION_POSITION_ESTIMATE path)


def test_mavsdk_backend_needs_package_and_says_so():
    try:
        import mavsdk  # noqa: F401
        return                                                       # real MAVSDK present: nothing to assert here
    except ImportError:
        pass
    try:
        MavsdkBackend()
    except RuntimeError as e:
        assert 'pip install mavsdk' in str(e)
    else:
        raise AssertionError('should have raised')


def _texture(h=240, w=320, seed=3):
    rng = np.random.default_rng(seed)
    base = rng.random((h // 8, w // 8)).astype(np.float32)
    big = np.kron(base, np.ones((8, 8), np.float32))
    k = np.ones(5, np.float32) / 5.0
    for ax in (0, 1):
        big = np.apply_along_axis(lambda v: np.convolve(v, k, mode='same'), ax, big)
    return (255 * (big - big.min()) / (big.max() - big.min())).astype(np.uint8)


def _flow_case(use_cv2, v_e, v_n, yaw=0.0, agl=10.0, f=600.0, dt=0.05):
    a = _texture()
    dx = -v_e * dt * f / agl                      # scene shifts opposite to the drone's rightward motion
    dy = v_n * dt * f / agl                       # forward motion -> scene moves toward image +y
    b = np.roll(np.roll(a, int(round(dx)), axis=1), int(round(dy)), axis=0)
    of = OpticalFlowOdometry(focal_px=f, use_cv2=use_cv2)
    assert of.update(a, dt, agl, yaw) is None
    return of.update(b, dt, agl, yaw)


def test_optical_flow_velocity_matches_truth_fft_and_cv2():
    for use_cv2 in (False, True):
        vx, vz, q = _flow_case(use_cv2, v_e=3.0, v_n=0.0)
        assert abs(vx - 3.0) < 0.35 and abs(vz) < 0.35 and q > 0.1, (use_cv2, vx, vz, q)
        vx, vz, q = _flow_case(use_cv2, v_e=0.0, v_n=4.0)
        assert abs(vz - 4.0) < 0.4 and abs(vx) < 0.35, (use_cv2, vx, vz, q)


def test_optical_flow_yaw_rotates_body_velocity_into_sim_frame():
    # drone facing East (yaw=+90deg) flying forward: body-forward == East
    vx, vz, q = _flow_case(False, v_e=0.0, v_n=0.0)
    a = _texture(); of = OpticalFlowOdometry(600.0, use_cv2=False)
    dy = 4.0 * 0.05 * 600 / 10.0
    b = np.roll(a, int(round(dy)), axis=0)
    of.update(a, 0.05, 10.0, np.pi / 2); vx, vz, q = of.update(b, 0.05, 10.0, np.pi / 2)
    assert abs(vx - 4.0) < 0.4 and abs(vz) < 0.4, (vx, vz)


def test_motion_detector_fallback_and_payload():
    det = MotionDetector()
    f0 = np.zeros((120, 160), np.uint8); f1 = f0.copy(); f1[40:70, 60:100] = 200
    assert det.detect(f0) == []
    out = det.detect(f1)
    assert out and out[0].label == 'motion' and 60 <= out[0].box[0] <= 61
    assert isinstance(make_detector(None), MotionDetector)           # no model -> safe fallback
    assert len(frame_to_payload(f1)) > 100


def test_yolo_runner_is_a_signed_binary_package_gated_by_sector_and_tier():
    import custom_ai as C
    from crypto_identity import DroneIdentity
    vendor = DroneIdentity('vendor'); ring = C.Keyring(); ring.trust('vendor', vendor.public_key)
    import profiles
    uc = (profiles.allowed_sectors() or ('demo',))[0]            # in a locked sector build the model must belong to that sector
    man = C.ModelManifest('site_model_v1.pt', '1', 'vendor', 'acme', uc, 'yolo', ram_mb=400, mflops=3700,
                          inputs=['frame'], outputs=['crack', 'obstruction'])
    pkg = C.AIPackage.create(man, b'PK\x03\x04fake-yolo-weights' * 50, vendor)
    rt = C.AIRuntime('d1', 'medium_hex', ring, 'acme')

    class FakeDet:
        def __init__(self, path): self.path = path
        def detect(self, frame):
            from hw.vision import Detection
            return [Detection('crack', 0.9, (0, 0, 5, 5)), Detection('tree', 0.8, (1, 1, 2, 2))]
    C.YOLO_FACTORY = FakeDet
    try:
        where, why = rt.load(pkg)
        assert where == 'onboard', (where, why)
        res = rt.infer('site_model_v1.pt', {'frame': np.zeros((8, 8), np.uint8)})
        assert res['detect'] and [d.label for d in res['detections']] == ['crack']          # only sector classes count
        bad = C.AIPackage(man, pkg.weights + b'x', pkg.signature)                            # tampered weights
        try:
            rt.load(bad); raise AssertionError('tampered YOLO weights loaded')
        except C.LoadError:
            pass
        small = C.AIRuntime('d2', 'small_quad', ring, 'acme')                              # 3.7 GFLOPs does not fit a small drone
        try:
            small.load(pkg); raise AssertionError('should not fit')
        except C.LoadError:
            pass
    finally:
        C.YOLO_FACTORY = None
