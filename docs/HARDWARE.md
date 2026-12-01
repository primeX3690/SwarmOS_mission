# Hardware layer — where MAVSDK, the UDP mesh and onboard vision plug in

```
 camera ──► hw/vision.py ──► detections ──► custom AI (.swai, runner 'yolo') ──► anomaly ──► evidence.py ──► operator (when in range)
    └─gray─► OpticalFlowOdometry ─(vx,vz)─► px4_nav_bridge.PX4NavBridge ─► belief ─► boids / ops engine ─► FlightBridge ─► PX4
 PX4 telemetry ─► FlightBridge ─► px4_nav_bridge (measured inputs) ─► VISION_POSITION_ESTIMATE back to PX4 when GPS is bad
 ledger (dag_consensus) ◄──► hw/udp_mesh.py ◄──► other drones (Wi-Fi / radio, no internet): DAGNODE gossip + LASTGASP burst
```

| Piece | File | Where it runs | Needs |
|---|---|---|---|
| Flight bridge (takeoff, offboard velocity, hold/RTL/land, geofence, watchdog, battery failsafe) | `hw/mavsdk_bridge.py` | companion computer (Jetson) next to PX4 | `pip install mavsdk`; SITL `udpin://0.0.0.0:14540`, hardware `serial:///dev/ttyTHS1:921600` |
| UDP mesh (DAG node gossip, last-gasp, signed, replay/flood protected) | `hw/udp_mesh.py` | every drone, one thread | a Wi-Fi ad-hoc / mesh-AP / IP radio; UDP port 14650 |
| Vision: YOLOv8 + optical flow | `hw/vision.py` | Jetson Orin Nano | `ultralytics` + TensorRT (`yolo export format=engine half=True imgsz=416`), `opencv-python` |
| Evidence (photo/video store-and-forward) | `evidence.py` | every drone | none |

Install the optional hardware stack separately: `pip install -r requirements-hw.txt`. Without it every module has a dry-run / numpy fallback and the whole test-suite still runs.

## Wiring recipe on a real drone (one process per drone)
```python
from hw.mavsdk_bridge import FlightBridge, MavsdkBackend, Limits
from hw.udp_mesh import UdpMesh
from hw.vision import OpticalFlowOdometry, make_detector
from px4_nav_bridge import PX4NavBridge

fb = FlightBridge(MavsdkBackend('serial:///dev/ttyTHS1:921600'), Limits(max_alt_m=120, geofence_radius_m=300))
fb.start(takeoff_alt_m=boids.launch_slot(my_id, n)['height'])             # staggered launch plan = same slots as the simulation
fb.attach_nav(PX4NavBridge(my_drone_proxy))
mesh = UdpMesh(my_drone, identity, authority, port=14650, bcast=('192.168.1.255',)).start()
while flying:
    fb.feed_navigation(dt)                       # telemetry -> navigator; VISION_POSITION_ESTIMATE back to PX4 if GPS < 3D
    planner_velocity = boids.apply_boids_rules(...)   # or the ops engine / sector plugin output
    fb.command_drone(my_drone)                   # clamped by geofence / speed / altitude band; planner silent -> HOLD -> RTL
    fb.supervise()                               # battery failsafes; call >= 5 Hz
    mesh.tick(dt)                                # HELLO + DAG gossip
    if fb.state in ('LAND',) or crash_detected: mesh.last_gasp('BATTERY_CRITICAL', pos, battery)
```

## Honest limits
* The MAVSDK backend is written against the public MAVSDK-Python API but could not be flown or run against SITL in the build sandbox (no `mavsdk`, no PX4);
  the logic is tested through `DryRunBackend`. First step on your side: PX4 SITL (`make px4_sitl gz_x500`), then one real airframe on a tether.
* `ultralytics`/TensorRT paths are lazy imports and untested here (no GPU); the numpy / OpenCV optical-flow path *is* tested against synthetic motion.
* UDP mesh has authentication and integrity but no confidentiality; add a pre-shared-key AEAD layer before field use.
* There is no proportional-navigation / terminal-guidance / weapon logic in this repo by design; the flight bridge only carries safe velocity commands.
