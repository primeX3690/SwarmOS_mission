"""Run fast, local-only SITL checks for both SwarmOS build modes."""

import importlib.util
import json
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import warnings
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace
from urllib.request import Request, urlopen


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
CORE_TESTS = (
    'tests/test_vehicle_profiles.py',
    'tests/test_dynamics_6dof.py',
    'tests/test_core_extensions.py',
    'tests/test_context_keys.py',
    'tests/test_store_forward.py',
    'tests/test_ops.py::test_gps_and_link_cut_swarm_keeps_formation_of_work_using_vio_uwb',
    'tests/test_ops.py::test_offline_online_mode_switch_changes_nav_mode_and_cloud_reporting',
    'tests/test_px4_bridge.py::test_cooperative_ranging_via_bridge_improves_denied_follower',
    'tests/test_nav_modes.py::test_gps_spoof_dragoff_detected_and_damage_bounded',
    'tests/test_hw_layer.py::test_flight_bridge_takeoff_frame_conversion_and_speed_clamp',
    'tests/test_hw_layer.py::test_gps_loss_feeds_vision_position_estimate_back_to_autopilot',
)


def _result(name, status, detail):
    return {'name': name, 'status': status, 'detail': str(detail).replace('\n', ' ')[:140]}


def _test_environment(mode):
    env = os.environ.copy()
    env['SWARMOS_BUILD_MODE'] = mode
    env.pop('SWARMOS_SECTORS', None)
    env.pop('SWARMOS_MANIFEST', None)
    paths = [str(ROOT / 'tests' / 'ursina_stub'), str(ROOT)]
    if env.get('PYTHONPATH'):
        paths.append(env['PYTHONPATH'])
    env['PYTHONPATH'] = os.pathsep.join(paths)
    return env


def _pytest_case(name, mode, selectors):
    command = [sys.executable, '-m', 'pytest', '-q', *selectors]
    try:
        completed = subprocess.run(
            command, cwd=ROOT, env=_test_environment(mode), capture_output=True,
            text=True, timeout=300,
        )
    except subprocess.TimeoutExpired:
        return _result(name, 'FAIL', 'pytest exceeded 300 seconds')
    output = (completed.stdout + '\n' + completed.stderr).strip()
    summary = next(
        (line.strip() for line in reversed(output.splitlines())
         if ' passed' in line or ' failed' in line),
        output[-140:],
    )
    return _result(name, 'PASS' if completed.returncode == 0 else 'FAIL', summary)


@contextmanager
def _build_mode(mode, sector):
    keys = ('SWARMOS_BUILD_MODE', 'SWARMOS_SECTORS', 'SWARMOS_MANIFEST')
    previous = {key: os.environ.get(key) for key in keys}
    os.environ['SWARMOS_BUILD_MODE'] = mode
    os.environ['SWARMOS_SECTORS'] = sector
    os.environ.pop('SWARMOS_MANIFEST', None)
    try:
        yield
    finally:
        for key, value in previous.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value


def _mode_probe(mode):
    os.environ['SWARMOS_BUILD_MODE'] = mode
    os.environ.pop('SWARMOS_SECTORS', None)
    import plugins
    import profiles
    from hw.vision import Detection
    from ops.sector_algorithms import action_labels, execute_action, filter_sector_detections
    from vision.edge_detector import EdgeDetector

    specs = tuple(plugins.discover())
    allowed_group = 'civilian' if mode == 'CIVILIAN' else 'defence'
    if not specs or any(spec.group != allowed_group for spec in plugins.discover().values()):
        raise AssertionError(f'{mode} loaded an unexpected plugin group')
    forbidden_group = 'defence' if mode == 'CIVILIAN' else 'civilian'
    if f'plugins.{forbidden_group}' in sys.modules or any(
        name.startswith(f'plugins.{forbidden_group}.') for name in sys.modules
    ):
        raise AssertionError(f'{mode} imported forbidden plugin modules')

    point = lambda x, z: SimpleNamespace(x=x, y=10.0, z=z)
    drones = [
        SimpleNamespace(id='D1', position=point(-1, 0), battery=20.0, state='flying'),
        SimpleNamespace(id='D2', position=point(1, 0), battery=15.0, state='flying'),
        SimpleNamespace(id='D3', position=point(0, 1), battery=90.0, state='grounded'),
        SimpleNamespace(id='D4', position=point(0, -1), battery=85.0, state='landed'),
    ]
    for spec in plugins.discover().values():
        labels = action_labels(spec.group, spec.sector, spec.id)
        if len(labels) != 3 or not all(isinstance(label, str) and label for label in labels):
            raise AssertionError(f'{spec.id} has invalid sector action labels')
        classes = tuple(spec.extra.get('detection_classes', ()))
        if not classes:
            raise AssertionError(f'{spec.id} has no sector detection rules')
        detection = Detection(classes[0], 0.9, (0, 0, 2, 2))
        if filter_sector_detections(spec.sector, (detection,), spec.id) != (detection,):
            raise AssertionError(f'{spec.id} did not accept its configured detection class')
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', RuntimeWarning)
            detector = EdgeDetector(sector=spec.sector, plugin_id=spec.id)
            if detector.detect(simulated=(detection,)) != (detection,):
                raise AssertionError(f'{spec.id} headless detection path did not return its sector match')
        bounds = (-10.0, -10.0, 10.0, 10.0)
        for action_number in (1, 2, 3):
            execute_action(spec.group, spec.sector, action_number, drones, bounds, spec.id)
    if profiles.build_mode() != mode:
        raise AssertionError(f'profile changed unexpectedly: {profiles.build_mode()}')
    print(f'{mode}: checked {len(specs)} plugins, 3 actions and sector-filtered detection')


def _profile_probe_case(mode):
    completed = subprocess.run(
        [sys.executable, str(Path(__file__).resolve()), '--probe-mode', mode],
        cwd=ROOT, env=_test_environment(mode), capture_output=True, text=True, timeout=90,
    )
    output = (completed.stdout + '\n' + completed.stderr).strip()
    detail = next((line for line in reversed(output.splitlines()) if line.strip()), 'no probe output')
    return _result(f'{mode} sector actions / vision / import isolation',
                   'PASS' if completed.returncode == 0 else 'FAIL', detail)


def _get_json(url):
    with urlopen(url, timeout=3.0) as response:
        return json.loads(response.read().decode('utf-8'))


def _post_action(url):
    request = Request(url, data=b'', method='POST')
    with urlopen(request, timeout=3.0) as response:
        return json.loads(response.read().decode('utf-8'))


def _gcs_sitl_case(mode, sector):
    from build_packager import build_package
    from core.autonomy_manager import AutonomyManager
    from gcs_dashboard.app import create_app
    from gcs_dashboard.publisher import TelemetryPublisher
    from gcs_dashboard.sitl import run_sitl
    from hw.vision import Detection
    from ops.store_forward import StoreForwardClient
    from vision.edge_detector import EdgeDetector
    import uvicorn

    with tempfile.TemporaryDirectory(prefix=f'swarmos-{mode.lower()}-sitl-') as temp:
        with _build_mode(mode, sector):
            package = build_package(mode, sector, temp)
            drone_manifest = package / 'drone_node' / 'manifest.json'
            gcs_manifest = package / 'gcs_client' / 'manifest.json'
            app = create_app(str(gcs_manifest), str(Path(temp) / 'gcs.sqlite3'))
            with socket.socket() as sock:
                sock.bind(('127.0.0.1', 0))
                port = sock.getsockname()[1]
            server = uvicorn.Server(uvicorn.Config(
                app, host='127.0.0.1', port=port, log_level='critical',
            ))
            thread = threading.Thread(target=server.run, name='sitl-gcs-validation', daemon=True)
            thread.start()
            try:
                deadline = time.monotonic() + 10.0
                while not server.started and thread.is_alive() and time.monotonic() < deadline:
                    time.sleep(0.05)
                if not server.started:
                    raise RuntimeError('local GCS did not start')
                base_url = f'http://127.0.0.1:{port}'
                manifest = _get_json(base_url + '/api/manifest')
                if manifest['mode'] != mode or manifest['plugin_id'] != (
                    'civil.mining' if mode == 'CIVILIAN' else 'def.recon'
                ):
                    raise AssertionError('GCS loaded a different profile or sector manifest')
                engine = run_sitl(str(gcs_manifest), base_url, seconds=0.2, drones=4, seed=19)
                state = _get_json(base_url + '/api/state')
                if len(state['drones']) != 4 or engine.tasks_progress()[1] == 0:
                    raise AssertionError('SITL telemetry or uploaded mission was not observed by GCS')
                publisher = TelemetryPublisher(base_url, interval_s=0.05)
                publisher.submit([
                    SimpleNamespace(
                        id='GUI-1', position=SimpleNamespace(x=1.0, z=2.0),
                        battery=88.0, state='flying', autonomy_mode='EDGE_AUTONOMOUS',
                        attitude=(0.25, -0.5, 1.0),
                    ),
                ])
                deadline = time.monotonic() + 5.0
                while time.monotonic() < deadline:
                    state = _get_json(base_url + '/api/state')
                    if any(drone['drone_id'] == 'GUI-1' for drone in state['drones']):
                        break
                    time.sleep(0.05)
                publisher.close()
                gui_drone = next(
                    (drone for drone in state['drones'] if drone['drone_id'] == 'GUI-1'),
                    None,
                )
                if (gui_drone is None or gui_drone['mode'] != 'EDGE_AUTONOMOUS' or
                        abs(gui_drone['roll'] - 14.3239) > 0.01 or
                        abs(gui_drone['pitch'] + 28.6479) > 0.01 or
                        abs(gui_drone['yaw'] - 57.2958) > 0.01):
                    raise AssertionError('interactive GUI attitude telemetry was not published to GCS')
                for action_number in (1, 2, 3):
                    action = _post_action(f'{base_url}/api/actions/{action_number}')
                    if not action['requires_operator_review'] or action['label'] != manifest['actions'][action_number - 1]:
                        raise AssertionError('GCS action label/review contract did not match the manifest')

                autonomy = AutonomyManager(loss_hold_s=0.1, recovery_hold_s=0.1)
                if autonomy.update(501.0, -100.0, 0.2) != autonomy.EDGE_AUTONOMOUS:
                    raise AssertionError('weak link did not select EDGE_AUTONOMOUS')
                client = StoreForwardClient(
                    base_url, Path(temp) / 'outbox.jsonl', lambda: autonomy.mode,
                    autostart=False,
                )
                label = 'slope_change' if mode == 'CIVILIAN' else 'vehicle'
                with warnings.catch_warnings():
                    warnings.simplefilter('ignore', RuntimeWarning)
                    detector = EdgeDetector(
                        sector=sector, plugin_id=manifest['plugin_id'],
                        manifest_path=str(drone_manifest), store_forward=client, drone_id='D0',
                    )
                found = detector.detect(simulated=(Detection(label, 0.9, (0, 0, 5, 5)),))
                if len(found) != 1 or client.sync_once() != 0:
                    raise AssertionError('offline detection was not buffered')
                event_id = client._read_events()[0]['event_id']
                if autonomy.update(10.0, -50.0, 0.2) != autonomy.LINK_ACTIVE:
                    raise AssertionError('restored link did not select LINK_ACTIVE')
                if client.sync_once() != 1:
                    raise AssertionError('buffered detection did not sync to GCS')
                detections = _get_json(base_url + '/api/state')['detections']
                if not any(event['event_id'] == event_id for event in detections):
                    raise AssertionError('GCS did not persist the relayed detection')
                client.close()
            finally:
                server.should_exit = True
                thread.join(timeout=10.0)
                app.state.store._db.close()
                if thread.is_alive():
                    raise TimeoutError('local GCS did not stop cleanly')
    return _result(f'{mode} package / SITL / GCS store-forward', 'PASS',
                   '4 drones streamed; 3 reviewed actions; offline detection synced after reconnect')


def _cpp_case():
    compiler = shutil.which('g++')
    if not compiler:
        return _result('C++ nav and safety kernels', 'SKIP', 'g++ was not found')
    cpp_dir = ROOT / 'cpp'
    flags = ['-O2', '-std=c++17', '-Wall', '-Wextra', '-I', str(cpp_dir)]
    probe_source = r'''
#include "nav_node.cpp"
int main() {
  using namespace swarmos::safety;
  const Vec3 position{0.0, 0.0, 0.0};
  const Vec3 peer{3.5, 0.0, 0.0};
  const Vec3 correction = uwb_separation(position, {peer});
  const Vec3 moved = position + correction * 0.1;
  if (correction.x >= 0.0 || norm(moved - peer) <= 3.5 || norm(moved - peer) >= 4.0)
    return 1;
  const std::vector<Vec3> centers{{2,0,0}, {-2,0,0}, {0,2,0}, {0,-2,0}, {0,0,2}, {0,0,-2}};
  for (const Vec3& center : centers) {
    const Vec3 force = obstacle_avoidance(position, {{center, 0.5}});
    if (dot(force, center) >= 0.0) return 2;
  }
  const Vec3 velocity = safety_velocity(position, {10,0,0}, {}, {}, 5.0);
  if (std::abs(norm(velocity) - 5.0) > 1e-8) return 3;
  const FlightCommand command = safety_flight_command(
      position, {4,0,0}, {0,2,4}, {}, {}, 6.0, 0.1);
  if (norm(command.velocity) > 6.0 || command.velocity.y <= 0.0 ||
      std::abs(command.bank_rad) < 1e-3 || std::abs(command.pitch_rad) < 1e-3 ||
      std::abs(command.yaw_rad) < 1e-3)
    return 4;
  return 0;
}
'''
    try:
        with tempfile.TemporaryDirectory(prefix='swarmos-cpp-sitl-') as temp:
            suffix = '.exe' if os.name == 'nt' else ''
            for mode, define, expected in (
                ('CIVILIAN', 'SWARMOS_MODE_CIVILIAN', 'PROFILE CIVILIAN MAXALT 120'),
                ('DEFENCE', 'SWARMOS_MODE_DEFENCE', 'PROFILE DEFENCE MAXALT 350'),
            ):
                binary = Path(temp) / f'nav_node_{mode.lower()}{suffix}'
                completed = subprocess.run(
                    [compiler, *flags, f'-D{define}', str(cpp_dir / 'nav_node_main.cpp'),
                     '-o', str(binary)],
                    cwd=ROOT, capture_output=True, text=True, timeout=60,
                )
                if completed.returncode:
                    raise RuntimeError(completed.stderr[-500:])
                run = subprocess.run(
                    [str(binary)], input='Q\n', capture_output=True, text=True, timeout=10,
                )
                if run.returncode or expected not in run.stdout:
                    raise AssertionError(f'{mode} C++ profile output was {run.stdout!r}')
            object_file = Path(temp) / f'nav_node{suffix}.o'
            compiled = subprocess.run(
                [compiler, *flags, '-c', str(cpp_dir / 'nav_node.cpp'), '-o', str(object_file)],
                cwd=ROOT, capture_output=True, text=True, timeout=60,
            )
            if compiled.returncode:
                raise RuntimeError(compiled.stderr[-500:])
            source = Path(temp) / 'avoidance_probe.cpp'
            source.write_text(probe_source, encoding='utf-8')
            probe = Path(temp) / f'avoidance_probe{suffix}'
            built = subprocess.run(
                [compiler, *flags, str(source), '-o', str(probe)],
                cwd=ROOT, capture_output=True, text=True, timeout=60,
            )
            if built.returncode:
                raise RuntimeError(built.stderr[-500:])
            tested = subprocess.run([str(probe)], capture_output=True, text=True, timeout=10)
            if tested.returncode:
                raise AssertionError(f'C++ safety probe exited {tested.returncode}')
    except Exception as error:
        return _result('C++ nav and safety kernels', 'FAIL', error)
    return _result('C++ nav and safety kernels', 'PASS',
                   'both profile builds; separation and obstacle kernels; 3D velocity, bank and pitch commands')


def _sixdof_case():
    try:
        from core.dynamics_6dof import Dynamics6DOF, RigidBodyState

        aircraft = Dynamics6DOF(
            'FIXED_WING',
            RigidBodyState((0.0, 10.0, 0.0), (4.0, 0.0, 0.0)),
        )
        max_roll = 0.0
        max_pitch = 0.0
        for _ in range(50):
            state = aircraft.step((0.0, 1.0, 4.0), 0.02, target_altitude=14.0)
            max_roll = max(max_roll, abs(state.attitude[0]))
            max_pitch = max(max_pitch, abs(state.attitude[1]))
        if max_roll < 0.08 or max_pitch < 0.08:
            raise AssertionError('fixed-wing turn did not produce bank and climb pitch')
        if (state.velocity[0] ** 2 + state.velocity[2] ** 2) ** 0.5 < aircraft.profile.stall_speed:
            raise AssertionError('fixed-wing airspeed fell below stall protection')

        quad = Dynamics6DOF(
            'QUADCOPTER',
            RigidBodyState((0.0, 10.0, 0.0), (0.0, 0.0, 0.0), (0.25, -0.15, 0.0)),
        )
        for _ in range(75):
            quad.step((0.0, 0.0, 0.0), 0.02, wind_acceleration=(2.0, 0.0, 1.0),
                      target_altitude=10.0)
        for _ in range(200):
            recovered = quad.step((0.0, 0.0, 0.0), 0.02, target_altitude=10.0)
        if max(abs(recovered.attitude[0]), abs(recovered.attitude[1])) > 0.06:
            raise AssertionError('quadrotor failed to recover attitude after wind gust')
    except Exception as error:
        return _result('6-DoF turn / stall / gust recovery', 'FAIL', error)
    return _result('6-DoF turn / stall / gust recovery', 'PASS',
                   'fixed-wing bank and climb pitch; stall-speed floor; quadrotor attitude recovery')


def _availability_results():
    weights = list((ROOT / 'plugins').glob('**/best.pt'))
    missing = [
        name for name, available in (
            ('OpenCV', importlib.util.find_spec('cv2') is not None),
            ('ultralytics', importlib.util.find_spec('ultralytics') is not None),
            ('sector best.pt weights', any(path.is_file() and path.stat().st_size for path in weights)),
        ) if not available
    ]
    if missing:
        yield _result('Physical YOLO / OpenCV inference', 'SKIP',
                      'missing ' + ', '.join(missing) + '; headless sector inference is covered')
    else:
        yield _result('Physical YOLO / OpenCV inference', 'SKIP',
                      'no camera configured; headless sector inference is covered')
    mavsdk_status = 'MAVSDK is not installed; ' if not importlib.util.find_spec('mavsdk') else ''
    yield _result('External PX4 / Gazebo MAVSDK', 'SKIP',
                  mavsdk_status + 'PX4/Gazebo is not started by this local validation; use the WSL launcher')


def _report(results):
    name_width = max(len('CHECK'), *(len(item['name']) for item in results))
    print('\nSITL VALIDATION REPORT')
    print(f"{'CHECK':<{name_width}}  {'STATUS':<6}  DETAIL")
    print(f"{'-' * name_width}  {'-' * 6}  {'-' * 54}")
    for item in results:
        print(f"{item['name']:<{name_width}}  {item['status']:<6}  {item['detail']}")
    passed = sum(item['status'] == 'PASS' for item in results)
    failed = sum(item['status'] == 'FAIL' for item in results)
    skipped = sum(item['status'] == 'SKIP' for item in results)
    print(f"\nSummary: {passed} PASS, {failed} FAIL, {skipped} SKIP")
    return 1 if failed else 0


def main():
    if len(sys.argv) == 3 and sys.argv[1] == '--probe-mode':
        _mode_probe(sys.argv[2])
        return 0

    results = []
    for mode in ('CIVILIAN', 'DEFENCE'):
        results.append(_pytest_case(
            f'{mode} core flight / mesh / EKF / autonomy / link',
            mode, list(CORE_TESTS),
        ))
        results.append(_profile_probe_case(mode))
    results.append(_pytest_case(
        'CIVILIAN vision / ArUco API / model slots',
        'CIVILIAN', [
            'tests/test_vision_sector_extensions.py',
            'tests/test_plugins_civilian.py::test_every_civilian_sector_has_own_ai_slot',
        ],
    ))
    results.append(_pytest_case(
        'DEFENCE non-kinetic mission behavior',
        'DEFENCE', ['tests/test_plugins_defence.py'],
    ))
    results.append(_pytest_case(
        'Single-sector physical package isolation',
        'CIVILIAN', ['tests/test_build_packager.py'],
    ))
    results.append(_cpp_case())
    results.append(_sixdof_case())
    for mode, sector in (('CIVILIAN', 'MINING'), ('DEFENCE', 'ISR')):
        try:
            results.append(_gcs_sitl_case(mode, sector))
        except Exception as error:
            results.append(_result(f'{mode} package / SITL / GCS store-forward', 'FAIL', error))
    results.extend(_availability_results())
    return _report(results)


if __name__ == '__main__':
    raise SystemExit(main())
