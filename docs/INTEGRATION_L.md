# Integration: formation.py / mesh_comms.py / PX4 + C++ (brief L)

## Files jo zip mein THI HI NAHI
`formation.py`, `mesh_comms.py`, `px4_drone.py` — `main.py`/`benchmark.py` inhe import karte hain par zip mein nahi the. Isliye:
- `formation_fallback.py` (same API: `get_formation_offsets`, `rotate_offset`, `move_toward_formation`); `main.py` pehle **tumhari real `formation.py`** try karta hai, na mile to fallback.
- `mesh_comms.py`: ops engine apna `ops/mesh.py` use karta hai (independent). `benchmark.py` ab bhi tumhari real `mesh_comms.py` chahta hai (`sync_dags`, `hacker_inject_fake_dag_node`).
- **Real files integrate karne ke liye:** unhe repo root mein rakho aur chalao `python tests/run_all.py test_repo_integration` (existing contract test) + `python main.py`. Jab tum file bhejoge, main contract mismatch fix karunga — bina dekhe maine unke saath integration *claim nahi* kiya.

## PX4 / MAVLink (`px4_adapter.py`)
Naya independent adapter (tumhari `px4_drone.py` overwrite nahi hoti): LOCAL_POSITION_NED / GPS_RAW_INT / SYS_STATUS / EXTENDED_SYS_STATE in; OFFBOARD velocity setpoint, VISION_POSITION_ESTIMATE, arm/takeoff/RTL, PARAM_SET (`EKF2_GPS_CTRL`/`EKF2_EV_CTRL`, `NAV_DLL_ACT`) out. GPS spoof/deny → EKF2 ko GPS fuse karna band + vision estimate feed.
```python
from pymavlink import mavutil
from px4_adapter import PX4Drone
link = mavutil.mavlink_connection('udp:127.0.0.1:14540')      # PX4 SITL
d = PX4Drone('d1', link); d.configure_failsafes(0); d.arm(); d.set_offboard(); d.takeoff()
# loop >= 10 Hz: engine sets d.velocity (command) ; d.move(dt) polls telemetry + streams setpoint
```
**Status:** fake MAVLink link se tested (`tests/test_px4_adapter.py`); **live PX4 SITL/hardware pe test nahi hua** — param names PX4 >= 1.14 ke hisaab se, apne version pe verify karo; offboard-mode switch timing pehli SITL run mein tune karni pad sakti hai. `NAV_DLL_ACT=0` link-loss RTL band karta hai — safety decision tumhari (RC-loss failsafe untouched).

## C++ navigator (`cpp/`)
`nav_core.hpp` (header-only: 4-state Kalman + GNSS guard + FULL/DEGRADED/DENIED + compile-time profile flags), `nav_node_main.cpp` (stdin/stdout line protocol), `Makefile` (`make -C cpp` → `nav_node`, `nav_node_civilian`, `nav_node_defence`). Python se: `PX4Drone(..., use_cpp=True)` (`CppNavProcess`). Tests: C++ build, honest-GPS no false alarm, jump + drag-off spoof flagged, denied mode, compile-time profile banner. C++ guard mein rollback nahi (Python reference mein hai). Windows: `g++` (MinGW) / MSVC se build karo; `make` ki jagah direct `g++ -O2 -std=c++17 cpp/nav_node_main.cpp -o nav_node.exe`.

## v4.2 update — primary wiring (no `formation.py` / `mesh_comms.py` / `px4_drone.py` in this repo)
`main.py` / `benchmark.py` use `boids.py` (flocking + formation API), `network_emulation.py` (mesh emulation + `sync_dags` / `hacker_inject_fake_dag_node`) and `px4_nav_bridge.py` via `flight_wiring.PX4Shadow`. `formation_fallback.py` is only the secondary fallback if the `boids` formation import fails. Real-hardware path: see `docs/HARDWARE.md`.

## Build / check the C++ navigator (optional)
The C++ navigator is only needed with `use_cpp=True` / `CppNavProcess()`. `python tools/check_cpp.py` tells whether it is built and runs on this OS and prints the exact build command (Linux: `make -C cpp`; Windows: MSYS2 UCRT64 + `pacman -S --needed mingw-w64-ucrt-x86_64-gcc make`, then `make` inside `cpp/` — produces static `.exe` files). Binaries are never shipped in the zip (an ELF built on Linux does not run on Windows).


## PX4 first-run checklist (SITL: `make px4_sitl_sih sihsim_quadx` — or `make px4_sitl sihsim_quadx` on PX4 <= 1.17)
Verified only against a fake link and a PX4 behaviour model in `tests/test_px4_adapter.py`; confirm each line on real PX4 and keep the logs.
1. **Heartbeat first.** `PX4Drone.wait_heartbeat()` before any command (commands sent earlier can be dropped); it also learns the target system id (PX4 instance N = sysid N+1).
2. **Order:** heartbeat -> arm -> takeoff -> reach altitude (PX4 holds) -> stream setpoints >= 1 s (>= 2 Hz) -> OFFBOARD. `PX4Drone.start_flight()` runs exactly this sequence; OFFBOARD is refused without a running setpoint stream and a takeoff command leaves OFFBOARD.
3. **Takeoff p5/p6/p7:** lat/lon = NaN (here), yaw = NaN, **p7 = altitude AMSL** (= home altitude + height, learned from GLOBAL_POSITION_INT.alt - relative_alt). Without a known home altitude the adapter sets `MIS_TAKEOFF_ALT` (relative) and sends p7 = NaN. If the vehicle climbs wrongly on the first run, log COMMAND_ACK and STATUSTEXT.
4. **PARAM_SET types:** PX4 INT32 params (`NAV_DLL_ACT`, `EKF2_GPS_CTRL`, `EKF2_EV_CTRL`) go as MAV_PARAM_TYPE_INT32 (6) with the int *bytes* packed into the float field (`encode_param`); REAL32 params (e.g. `MIS_TAKEOFF_ALT`) as type 9. Confirm with `param_confirmed()` (PARAM_VALUE echo) or `param show NAME` in the PX4 shell. Names are PX4 >= 1.14.
5. **Make target** depends on the PX4 version you check out (see header). SIH multi-instance: `./Tools/simulation/sitl_multiple_run.sh 3 sihsim_quadx px4_sitl_sih` on current main, or `px4 -i N` by hand; MAVLink for MAVSDK/pymavlink is 14540+N.
