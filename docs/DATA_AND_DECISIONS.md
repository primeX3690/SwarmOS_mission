# What data SwarmOS needs, and what decision it takes with it  (brief point 6)

Layering: **flight/sensor interface** (PX4 via MAVSDK, `hw/`) feeds numbers in → **swarm intelligence** (`ops/engine.py`: decentralised task auction, roles, relief, threat response)
and the **DAG consensus ledger** (`dag_consensus.py`, SHA-256 + per-drone Ed25519) take the decisions → commands go back out through the same bridge. No decision needs a master node.

| Sensor / source | Data | Module | Decision it drives | If it fails |
|---|---|---|---|---|
| **IMU** (accel + gyro) | orientation, acceleration | `navigation.Navigator` (4-state Kalman, velocity-bias state), PX4 estimator | attitude hold, dead-reckoning between fixes | Kalman falls back to last bias-corrected velocity; drift budget `docs/NAVIGATION.md` |
| **Optical-flow camera** (optical flow) | ground-relative velocity (vx, vz) | `hw/vision.OpticalFlowOdometry` → `px4_nav_bridge.PX4NavBridge.on_velocity()` | GNSS-denied dead reckoning (bounded drift) | switch to IMU+baro only, larger sigma |
| **UWB ranging** (peer to peer) | inter-drone distance | `navigation` cooperative localisation, `ops/engine` separation | collision avoidance (`sep_radius`), relative position when GNSS is gone | vision relative-vector fallback |
| **GNSS / RTK** | position fix | `nav_modes.GNSSGuard` (innovation gate, consistency, spoof check) → FULL / DEGRADED / DENIED mode | trust or reject the fix; mode switch without filter reset | mode DENIED, mission continues on VIO + terrain fixes |
| **Barometer / radar altimeter** | altitude, terrain height | `terrain_match` (TERCOM-style profile match) | absolute position fix every ~300 m without GNSS | no fix on flat terrain (reported as ambiguous) |
| **Camera (RGB)** | frames | `hw/vision` YOLOv8 (`custom_ai.YoloRunner`), `hw/cnn` CNN (`custom_ai.CnnRunner`), `MotionDetector` | anomaly yes/no → photo + hash + GPS → alert | motion-detector fallback keeps the pipeline alive |
| **Thermal (LWIR) camera** | radiometric frame | `hw/thermal` (adaptive threshold, size gate, 2-frame persistence, pixel→ground→GPS) | survivor / heat-signature finding in SAR | RGB detector only |
| **Radio (RSSI / SINR / PER)** | link quality | `spectrum` (link budget, FHSS from shared key, jammer models) | hop channel, mark link jammed, route around | mesh keeps P2P multi-hop (`ops/meshroute`) |
| **Mesh heartbeat + gossip** | peer liveness, task state | `ops/mesh`, `ops/engine` (hb 0.2 s ×3 misses) | declare drone lost → re-auction its tasks (CBAA), relief drone launch | n/a — this *is* the failure detector (measured 0.6 s) |
| **Battery V/I** | remaining %, drain | `endurance.BatteryDrain`, `ops/engine` | rotate (relief takes rows) / RTH / land | worst-case drain table per airframe |
| **Tank level** (spray) | litres remaining | `ops/spray.Sprayer` | row-level budgeting, valve, refill turnaround | drone with empty tank is excluded from bids |
| **Wind** (estimate) | m/s vector | `ops/spray.drift_offset`, `endurance` | spray valve uses the drifted landing point; range/endurance correction | assumed calm |
| **Operator command** | mission upload / mode (Online / Offline / Auto) | `ops/engine.upload_mission` — logged as `MISSION_CMD` with the spec's sha-256 into the signed ledger | every drone adopts the same plan; mode switch | swarm continues the mission if the operator is lost |

## Decision rules in one place
1. **Who flies which row** — CBAA auction every 0.4 s on row length + battery + position; ownership gossiped, conflicts resolved by (bid, id).
2. **Is a drone gone** — 3 missed 0.2 s heartbeats → peers mark it lost → its tasks are re-auctioned (no coordinator).
3. **Is a drone lying** — unsigned / bad-signature / revoked-key messages are rejected; ≥ quorum accusations revoke its key.
4. **Is an anomaly real** — detector (YOLO/CNN/thermal) inside the sensor footprint → evidence captured (photo hash into the ledger) → alert with local + GPS position.
5. **Do I trust GNSS** — innovation gate vs the filter's own covariance + consistency check; otherwise DENIED mode.
6. **Online vs offline** — OFFLINE: P2P mesh only. ONLINE: gateway uplink. AUTO: uplink when any drone has it, else mesh; evidence resumes from the byte where the link dropped.
