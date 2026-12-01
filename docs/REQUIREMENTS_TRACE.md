# Requirement → implementation → proof  (14-point brief)

Run everything: `python tools/verify_requirements.py` (writes `reports/REQUIREMENTS_STATUS.md`). **S** = implemented and measured in simulation, **H** = needs real hardware to prove.

| # | Requirement (incl. sub-points) | Where it lives | Proof you can run | Status |
|---|---|---|---|---|
| 1 | Endurance, capacity, battery life, range, runtime, speed, capability, payload | `endurance.py` (power curve, density altitude, temperature-derated battery, wind, payload sweep, sortie + swarm planning), `docs/ENDURANCE.md` | `python endurance.py`, `tests/test_endurance.py`, row 1 | S |
| 2 | Start the mission once, no stick input: area scan, surveillance, site monitoring, **spraying**, crop inspection, rail patrol; fault → alert + photo + exact GPS | `ops/engine.py` (auction, relief, evidence), plugins `civil.agri/railway/perimeter/…`, `ops/spray.py` (rate control, polygon-clipped rows, drift-aware valve, tank budget), `geo.py` (lat/lon in alerts) | `python -m ops.headless --profile civilian --sector agri`, `tests/test_spray_geo.py`, row 2 | S |
| 3 | Live alert with HD photo + exact GPS over 4G/5G | ONLINE/AUTO uplink in `ops/engine.py`, `evidence.py` (thumb first, full file resumable, sha-256 checked against the ledger) | row 3; `tests/test_evidence.py` | S (modem driver = H) |
| 4 | Swarm splits the area; failed/low-battery drone replaced automatically | CBAA re-auction, `BATTERY_ROTATE`, reserve launch, `TANK_EMPTY` refill | row 4; `tests/test_ops.py` | S |
| 5 | Offline mesh first, then Online / Offline / Auto-switch | `eng.online_mode`, `ops/mesh.py`, `hw/udp_mesh.py`; F7 in the window demo | row 5 | S |
| 6 | Define needed data (optical flow, IMU, UWB …) and the decision taken | `docs/DATA_AND_DECISIONS.md` | row 6 | doc + code |
| 7 | Endurance table, GPS-denied nav, jammer protection, spoof protection | `navigation.py`, `nav_modes.py` (GNSSGuard), `terrain_match.py`, `spectrum.py` (FHSS from shared key, link budget, jammer models), `trust.py` | `tests/test_navigation.py`, `test_nav_modes.py`, `test_spectrum.py`, `reports/drift_budget.md`, row 7 | S |
| 8 | Object detection: YOLOv8 · CNN · CV | `hw/vision.py` (YOLOv8 TensorRT/ONNX/PT, optical flow, motion detector), `hw/cnn.py` + `custom_ai.CnnRunner` (pure-numpy CNN, trained, signed `.swai`), `hw/thermal.py` | `python tools/train_demo_cnn.py` (99.8% held-out), row 8 | S (YOLO weights = you train; H for onboard speed) |
| 9 | 20 drones, 6 lost → survivors reorganise < 1 s and finish | decentralised CBAA + heartbeat detector | `python tools/attrition_benchmark.py` → `reports/attrition_20_kill6.md` (worst 0.7 s, mission completes, 0 collisions) | S |
| 10 | 100 drones share data with no internet / tower | `ops/meshroute.py` (MPR flooding, link-state unicast, collision radio model) | `python tools/mesh_benchmark.py` → `reports/mesh_100.md` (**latency is measured, not zero**) | S |
| 11 | Demonstrator: 8–10 drones, surveillance, comm failure, anomaly, battery failure, auto recovery on one dashboard | `ops/dashboard.py` | `python -m ops.dashboard` → `reports/dashboard.html` (one offline file) | S |
| 12 | Target applications | `docs/TARGET_APPLICATIONS.md` → plugins | row 12 | S |
| 13 | SAR: thermal search · coordinated scan · continuity on comm loss · damage photos · situation record · safe-distance observation · tamper-evident evidence | `hw/thermal.py`, plugin `civil.sar`, `civil.building_inspection`, `ops/sitrep.py` (signed record), `def.contain_track` (stand-off), ledger | `python -m ops.headless --profile civilian --sector rescue`, row 13 | S (real LWIR camera = H) |
| 14 | Hardware-agnostic, nano → 25 kg+ | `hw/airframe_profile.py`, `endurance.CATALOG` (nano … 55 kg heavy-lift, VTOL), `hw/mavsdk_bridge.py` | `tests/test_requirements_v43.py`, row 14 | S (flying a 25 kg machine = H) |

## What this does NOT prove (hardware reality)
* No real flight: physics is simulated (wind, battery, link, GNSS). PX4 SITL has **not** been run from this repo (adapter tested against a fake link + PX4 behaviour model only); real airframes are not tested.
* **Latency is not zero.** Mesh latency is hops × (airtime + backoff): ~9 ms for 100 nodes on a Wi-Fi-class radio, ~125–170 ms on a 250 kbps FHSS link (`reports/mesh_100.md`).
* "Reorganise in < 1 s" = ownership of every orphaned task decided by the survivors (0.4–0.7 s measured); physically re-flying those rows takes the usual mission time.
* YOLOv8 weights are not shipped — train on your imagery (`custom_ai.sign_model_file`). The demo CNN is trained on synthetic thermal patches only.
* Thermal frames are simulated (ambient + NETD noise + clutter + decoys); feed real radiometric frames to `hw.thermal.detect()`.
* Spray model: droplet drift uses a single terminal velocity and the sim wind; real nozzles/atomisation need calibration.
* 4G/5G modem, real FHSS radio and UWB driver are interfaces + simulation here.
