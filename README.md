# SwarmOS — Decentralized AI Swarm Drone System (Blockchain/DAG-Secured)

**A decentralized swarm AI drone platform demonstrating collective and individual on-device intelligence, blockchain/DAG-inspired tamper-evident mesh networking, and mission resilience — built for both military and civilian dual-use deployment.**

---

## v4.3 — what is new (all measured; see `docs/REQUIREMENTS_TRACE.md`)
| Area | Command / file |
|---|---|
| 14-point requirement check | `python tools/verify_requirements.py` → `reports/REQUIREMENTS_STATUS.md` |
| Demonstrator dashboard (10 drones, comm failure, battery failure, recovery) | `python -m ops.dashboard` → `reports/dashboard.html` |
| Sector demo without a window (profile/sector aware, sector's own anomaly kinds) | `python -m ops.headless --profile civilian --sector railway` (`--list` shows sectors) |
| Window demo keys | `docs/DEMO_SCRIPT.md` (F1–F9, M/1-4/O/T/Y/K/H/J/U/G/E/L) |
| Coverage engineering (side-lap, footprint reach, line tracking) | `ops/tasks.py`, `ops/engine.py` — 100% of planted anomalies found in 360/360 sweeps |
| Precision spraying (polygon geofence, rate control, tank budget) | `ops/spray.py`, `plugins/civilian/agri.py: spray_mission` |
| Thermal survivor search · numpy CNN (signed) · airframe scaling nano→25 kg+ | `hw/thermal.py`, `hw/cnn.py` + `tools/train_demo_cnn.py`, `hw/airframe_profile.py` |
| Attrition 20→14 benchmark · 100-node mesh benchmark | `tools/attrition_benchmark.py`, `tools/mesh_benchmark.py` → `reports/` |
| Signed situation report (tamper-evident) | `ops/sitrep.py` |
| Exact GPS in alerts | `OpsConfig(home_latlon=(lat, lon))`, `geo.py` |

## Key Advantages

- **Fully decentralized** — no ground station, cloud server, or single lead drone is required for the swarm to coordinate; every unit can independently continue the mission
- **Two interchangeable AI modes** — Collective (Boids-based emergent flocking) and Individual (adaptive, federated-learning agents) — letting the same platform switch coordination strategy based on mission needs or communication conditions
- **Blockchain/DAG-inspired data integrity, hardened at the ingestion point** — mission events are hash-chained and replicated across the mesh; tampered data is rejected the moment it's offered by a peer, not just flagged after the fact, and repeat offenders are automatically quarantined
- **Lightweight by design** — the blockchain/DAG layer only secures mission-critical events, not continuous telemetry, keeping it viable for real flight hardware rather than a heavy, impractical full-blockchain implementation
- **Validated by an automated benchmark suite** — every core capability (formation accuracy, collision avoidance, threat response, fault tolerance, mesh consensus, tamper detection) is measured across N=20 seeded, repeatable runs — not just manually observed
- **Dual-use from the ground up** — the same coordination engine serves both defense (reconnaissance, contested-environment resilience) and civilian (agriculture, disaster response, infrastructure inspection) missions

---

## Problem

Real-world drone swarms — whether used for defense reconnaissance, disaster response, or agricultural monitoring — depend on coordination that must survive failure. Most existing systems rely on centralized control, which creates a single point of failure: if the control node or a critical unit is lost, the mission can collapse.

SwarmOS explores an alternative: a swarm that coordinates collectively, shares mission data across a mesh network, and continues its mission even when individual units are destroyed or disconnected.

## What This Project Demonstrates

SwarmOS is a real-time 3D simulation (Python + Ursina Engine) built entirely solo, without any external funding or team, on consumer-grade hardware. It models eleven distinct capabilities relevant to real swarm deployment:

1. **Autonomous takeoff & landing sequencing** — staggered, realistic launch and recovery
2. **Collective Intelligence (Mode A)** — emergent flocking behavior via the Boids algorithm (separation, alignment, cohesion) — no central controller
3. **Individual Intelligence (Mode B)** — per-unit adaptive agents that learn from experience and share learned knowledge with nearby units over the mesh (see *Federated Learning* below)
4. **Dynamic Formation Flying** — Grid, Circle, V, and Expanding-Square formations, maintained while patrolling a moving path
5. **Real-time Obstacle Avoidance** — swarm reroutes around static obstacles without breaking coordination
6. **Threat Response** — two configurable behaviors: *flee* (evasion) and *surround* (containment)
7. **Fault Tolerance / Resilience** — when a unit is destroyed, the swarm automatically re-forms without manual intervention
8. **Mesh-Networked Data Sharing** — units within communication range replicate mission data to each other in real time (visualized as live connection links)
9. **Hardened, Hash-Linked Mission Ledger** — every mission event (launch, threat detected, unit lost) is recorded in a tamper-evident, hash-chained DAG ledger per unit; incoming data from a peer is validated *before* it's accepted, so a tampered node can never enter the ledger or propagate further
10. **Data Survivability** — before a unit is lost, its ledger is force-synced to the nearest surviving unit, so mission history is never dependent on any single node
11. **Area Coverage Tracking** — a real-time visual record of which zones the swarm has covered, relevant to both reconnaissance verification and field monitoring

## Dual-Use Design: Defense + Civilian

SwarmOS was deliberately designed around **two operating intelligence modes** that map directly onto two use-case families:

| Mode | Behavior | Defense / Security Application | Civilian Application |
|---|---|---|---|
| **Mode A — Collective Brain** | Emergent, self-organizing group behavior (Boids) | Coordinated reconnaissance, saturation coverage, group maneuvering under threat | Coordinated field surveying, synchronized agricultural spraying/monitoring |
| **Mode B — Individual Brain** | Independent, adaptive decision-making, federated across the mesh | Resilient operation when communications are degraded or jammed | Distributed sensor coverage where units operate autonomously across a wide area |

The same underlying engine — formation flying, obstacle avoidance, threat response, mesh data-sharing, and the hardened tamper-evident ledger — supports both a **tactical defense scenario** (area denial, reconnaissance, threat interception) and a **civilian scenario** (disaster search-and-rescue, crop monitoring, infrastructure inspection). This is intentional: the coordination and resilience problem is identical across both domains — only the payload and mission objective change.

## Why This Matters

Most swarm demos show flocking. Few demonstrate what happens when the mission is attacked, a unit is destroyed, or the network is under threat — and fewer still show how mission-critical data survives that failure, or prove it with repeatable numbers rather than a one-off demo. SwarmOS was built to prove the coordination and resilience layer first — and now to prove it automatically, on every run — before investing in mission-specific payloads or hardware.

## Tech Stack

- **Language:** Python
- **Engine:** Ursina (built on Panda3D) for real-time 3D rendering
- **Core Algorithms:** Boids flocking, federated Q-learning agents, formation-offset geometry with patrol-path rotation, SHA-256 hash-chained DAG ledger with per-drone Ed25519 signatures and ingestion-time validation
- **Testing:** headless automated benchmark suite (`benchmark.py`) that exercises the real simulation modules directly — no separate reimplementation
- Built and tested on consumer hardware (Ryzen 3, 8GB RAM) — no GPU or cloud compute required


## Run It Yourself

```bash
git clone <your-repo-url> swarmos
cd swarmos
python -m venv venv
venv\Scripts\activate        # Windows
pip install -r requirements.txt     # ursina + cryptography (Ed25519 signatures)
python main.py
```

## Controls

| Key | Action |
|---|---|
| `M` | Toggle Mode A (Collective) ↔ Mode B (Individual) |
| `1` / `2` / `3` / `4` | Grid / Circle / V / Expanding-Square formation (patrolling) |
| `O` | Toggle obstacle + avoidance |
| `T` | Toggle threat — flee behavior |
| `Y` | Toggle threat — surround behavior |
| `K` | Destroy a random unit (test resilience) |
| `H` | Toggle area-coverage heatmap |
| `J` | Toggle jammer zone (RF link-budget jamming) + inject a forged (valid-hash, unsigned) DAG event |
| `U` | Cycle jammer type: barrage / spot / sweep / follower |
| `E` | Show nav-error lines (true position → believed position) |
| `L` | Initiate landing sequence |
| `G` | Toggle GNSS-denied navigation (units navigate from a Kalman belief, not true position) |

## Engineering Model (v2 — design-gap fixes)

| Area | Before | Now |
|---|---|---|
| **GNSS-denied** | `estimated_position` drifted, but all navigation used the *true* position | `navigation.py`: per-drone 4-state Kalman filter (position + VIO/INS velocity bias). RTH, obstacle/threat avoidance, formation targets and RL state use the **belief**; GNSS fix, landmark beacons and comms-linked UWB ranging correct it; GNSS also drops inside the jammer's (wider) GNSS-jam range |
| **Jammer** | coin-flip "hop"; jammed drones kept full comms | `spectrum.py`: log-distance link budget + SINR→PER, HMAC-keyed FHSS, spot / sweep / barrage / follower jammers, adaptive frequency hopping (blacklist). Jammed links go down: no mesh sync, no ranging, no comm lines |
| **DAG hash** | unkeyed — a forged event with a correct SHA-256 was accepted | Ed25519 per-drone signatures, authority-issued certificates (`crypto_identity.py`), content-bound node ids, shared genesis, parent-closure on merge |
| **Physics** | `apply_gravity_correction` / `apply_sensor_noise` never called | vertical thrust-vs-gravity dynamics (PD+I, battery sag, OU gust) wired into `Drone.move`; Gaussian sensor noise feeds GNSS fixes and relative sensing |
| **Mode B** | random-walk and Q-learning both wrote `velocity` | adaptive agent is the single planner (exploration lives inside ε-greedy); decision timer is time-based; `mode_b.py` is no longer called |

Run the checks: `python tests/run_all.py` (headless; no window needed). `tests/test_repo_integration.py` auto-activates against your real `formation.py` / `mesh_comms.py` / `px4_drone.py` when they are in the folder (SKIP otherwise).

**PX4:** `px4_nav_bridge.py` runs the same Kalman navigator from *measured* inputs only (EKF/VIO velocity, GPS fix type, UWB ranges, landmarks) and can emit MAVLink `VISION_POSITION_ESTIMATE` args for GNSS-denied flight. Wiring instructions are in its docstring.

**Known limits (honest):** signatures prove *who* wrote an event, not that it is *true* — a captured drone holding a valid key can still sign lies (reputation, quorum and key revocation are the mitigations). Cooperative localization is slightly optimistic for relayed (multi-hop) peers (mean NEES ≈ 3 vs ideal 2). AFH blacklist gossip is idealised (fixed lag). The demo `HOP_KEY` in `config.py` must be provisioned per mission on real hardware. Cooperative ranging assumes UWB-class ranging hardware.

## Automated Benchmark Results

> Refreshed for v4.3: `python benchmark.py --runs 20 --no-swarm100` (report: `benchmark_report.json`). Numbers differ from the early build because the swarm now steers on *noisy relative sensing and believed positions* (not ground truth), so formation error is larger but honest.

Every number below comes from `benchmark.py` — a headless test harness that calls the **exact same functions** the live simulation uses (`boids.py`, `formation.py`, `threat.py`, `obstacle.py`, `dag_ledger.py`, `mesh_comms.py`), run **20 times with different random seeds**, not a single manual observation. Full raw output: `benchmark_report.json` (regenerate anytime with `python benchmark.py --runs 20`).

| Metric | Result (N=20 runs) |
|---|---|
| Swarm size tested | 15 units per run, real-time capable on consumer hardware (Ryzen 3, 8GB RAM) |
| Collision events (Mode A, Boids) | **0 collision events in 20/20 runs** — minimum pairwise distance mean 1.39 units (worst case 0.63) |
| Formation convergence error — Grid / Circle / V / Expanding-Square | Mean position error ≈ 4.07 units for all four shapes (max 5.76) with noisy relative sensing — identical across shapes, stable across seeds (stdev 0.31) |
| Obstacle avoidance | Mean 2.0 boundary penetrations per run (min 0, max 12); mean minimum distance to the obstacle 3.41 units |
| Threat — flee response | **99.7% escape rate** — 14.95/15 drones cleared the threat radius on average (min 14/15) |
| Threat — surround response | Mean 12.95/15 drones within the ring tolerance; mean ring error 0.248 units |
| Fault tolerance (unit loss) | **Zero mission-data loss** — nearest surviving unit's ledger fully absorbed the lost unit's mission history before removal, every run |
| DAG tamper handling — baseline blind merge | Tampered node **propagates to all 8/8 units**; only post-hoc `validate_full_dag()` flags it (this is the weakness the hardened layer fixes) |
| DAG tamper handling — hardened merge (`dag_consensus.py`) | **0/7 honest units infected**, attacker quarantined by 7/7 honest units, honest ledgers stayed consistent — every run |
| Mesh sync convergence | Full swarm consensus (identical ledgers) in **2 sync rounds** (min 2, max 2) |

### Security: Consensus Hardening (`dag_consensus.py`)

The baseline DAG ledger above detects tampering *after* accepting it — good enough to know something is wrong, but the bad data has already entered the mesh. `dag_consensus.py` closes that gap: incoming data is validated **before** it's accepted into a unit's ledger.

Demonstrated result from the module's self-test:
- Baseline `merge()`: tampered node **is accepted** into the ledger; only a manual `validate_full_dag()` scan catches it afterward
- Hardened `merge()`: tampered node is **rejected at the door** (`{'accepted': 2, 'rejected': 1}`) — the ledger never goes invalid in the first place
- After repeated bad data from the same source, that source is automatically **quarantined** and all further data from it is rejected without inspection — tying directly into the existing `drone.compromised` flag already used by the Boids separation logic

### Federated Learning (`adaptive_agent.py`)

Mode B's decision-making has moved from a 2-boolean rule table to a richer, persistent, **mesh-shared** learning agent:

- State space now includes threat/obstacle distance (near/mid/far), local crowd density, and battery level — not just binary flags
- **Federation**: when two units are within mesh range, they don't just sync mission data — they blend their learned Q-tables. Demonstrated result: a "rookie" agent that has *never itself encountered a threat* correctly learns the veteran's evasive action purely through federation
- Q-tables persist to disk between sessions (`save_q_table()` / `load_q_table()`), so the swarm doesn't relearn from zero on every run

*A fully instrumented benchmark mode (automated success-rate, collision-rate, and latency logging across many runs) was the top open item in the previous version of this README — it's what `benchmark.py` above now provides.*

## Vision: Where SwarmOS Is Going

What's in this repository is a **proof-of-concept**, deliberately kept lightweight so it could be built and tested solo, without funding, on a basic laptop. It is the first step toward a much larger system: a **fully decentralized AI drone swarm secured by blockchain/DAG principles**, designed from day one to serve both military and civilian missions on the same underlying platform.

### The full system this is building toward

**1. Decentralized AI, not scripted rules.**
Coordination started on two intentionally simple, transparent models — Boids-based collective flocking (Mode A) and independent rule-based agents (Mode B) — chosen specifically so the *coordination architecture* could be proven first, without hiding it behind a black-box model. Mode B has since taken its first real step past that baseline: a federated, persistent learning agent (above) replaces the fixed rule table, so units reason from experience — their own and their neighbors' — rather than a fixed formula, while still requiring no central controller. Both modes stay decentralized by design: no single drone, ground station, or cloud server is required for the swarm to keep functioning.

**2. Blockchain and DAG — used only where they earn their cost.**
A full blockchain on every drone would be too heavy for real flight hardware, so the design is deliberately **lightweight and selective**: a hash-linked DAG ledger records only mission-critical events — launch, threat detection, unit loss, data handoff — not continuous telemetry, and now validates data at ingestion rather than after the fact (above). The target architecture extends this further into a proper multi-unit **DAG-based consensus layer** (in the spirit of IOTA's Tangle) with reputation-weighted confirmation across the whole mesh, not just pairwise merges. Blockchain/DAG is used here as a **data-integrity and survivability layer**, not as a buzzword — it exists specifically so mission data cannot be silently altered or lost when units are damaged, jammed, or captured in contested environments.

**3. Why this matters now.**
Drone swarms are being adopted rapidly in both domains at once — militaries need coordination that survives jamming, GPS-denial, and unit losses in contested environments; civilian operators (agriculture, disaster response, infrastructure inspection) need the same resilience against far more mundane failures (weather, battery loss, hardware faults). Both domains are converging on the same unsolved problem: **coordination and data integrity that don't depend on a single point of control.** SwarmOS is built so the same core engine — decentralized coordination, tamper-evident mesh data, adaptive coverage — serves both, with only the mission payload and objective changing between a defense deployment and a civilian one.

### Path to deployment

```
1. Software simulation (this repository)
   → Prove the coordination, resilience, and mesh-ledger logic in a
     controlled, fast-iterating environment, backed by an automated
     benchmark suite. COMPLETE.

2. 2. Emulation
   → Coordination stack runs through a PX4-style MAVLink adapter
     (px4_adapter.py, tested against a fake link + a PX4 behaviour model).
     Live PX4 SITL run (3 concurrent instances) is PENDING: px4_drone.py /
     main_emulation.py are not part of this repository. See INTEGRATION.md
     Section 4 and docs/INTEGRATION_L.md "PX4 first-run checklist".


3. Hardware prototype (MVP)
   → Port the proven coordination logic onto real flight controllers
     (PX4/Pixhawk), migrating the real-time control layer to C++, and test
     the software on a small fleet of existing commercial drones first —
     validating that the coordination logic holds up outside simulation
     before committing to custom hardware.

4. Dedicated hardware + mass-scale deployment
   → Once the software is validated on existing hardware, design
     purpose-built drone hardware around SwarmOS specifically — optimized
     for the mesh communication range, onboard compute needs, and
     dual-use payload requirements the software demands — and scale to
     multi-swarm, mass deployment across both defense and civilian
     missions.
```

This order is deliberate: **software first, on hardware that already exists, before any custom hardware is designed.** It's the cheapest and fastest way to validate whether the coordination and consensus design actually holds up in the real world before scaling capital, time, and hardware risk.

### Hardware-agnostic by design

A core design goal for SwarmOS is that the coordination software itself should not be tied to any specific drone or airframe. The intent is for the same software layer to run on **existing commercial and industrial drones regardless of size, weight class, or manufacturer** — from small quadcopters up through heavy-lift platforms (50kg+ payload-class drones included) — by targeting the coordination and communication layer independently of flight-controller hardware, rather than requiring a proprietary airframe from day one. This is what makes the "existing hardware first" step in the roadmap above realistic: the same SwarmOS coordination logic should be portable across whatever drones are already available, with only a thin integration layer needed per flight-controller/hardware combination. Purpose-built dedicated hardware, described in stage 4 above, comes later — designed around the software once it's proven, not as a prerequisite for the software to work.

## Roadmap

- Physics-realistic flight dynamics (aerodynamics, wind resistance, battery constraints — partially modeled)
- Hardware-in-the-loop testing on real flight controllers (PX4/Pixhawk), migrating the real-time control layer to C++
- Adaptive coverage redirection — units automatically retask toward under-covered zones based on live heatmap data
- Multi-swarm coordination (swarm-of-swarms)
- Full mesh-wide DAG consensus (beyond pairwise hardened merge) with reputation-weighted confirmation

## About the Builder

Built solo by [Raghavendra Pratap Singh] — a self-taught, India-based developer exploring autonomous systems and swarm intelligence, without a formal CS degree or company backing. This project is part of a broader portfolio aimed at advancing autonomous robotics research toward long-term goals in space exploration and distributed robotic systems.


---
## v3 additions (12-point brief) — swarmos-final-v3
Nothing was deleted. New: **profiles/plugins** (Mode A defence / Mode B civilian as separate builds — `docs/ARCHITECTURE.md`), **ops engine** (`ops/`: signed mission, CBAA bidding, self-heal, link-cut autonomy, RTH, battery rotation, anomaly alerts, online/offline gateway),
**nav modes + GPS spoof guard + terrain matching** (`nav_modes.py`, `terrain_match.py`, `docs/NAVIGATION.md`), **trust** (reputation/quorum/key revocation, `trust.py`), **endurance model** (`endurance.py`, `docs/ENDURANCE.md`),
**custom AI plugin architecture** (`custom_ai.py`, `fleet.py`, `docs/CUSTOM_AI.md`), **PX4/MAVLink adapter + C++ nav core** (`px4_adapter.py`, `cpp/`), Ursina F1–F9 demo (`docs/DEMO_SCRIPT.md`).
Quick start: `pip install -r requirements.txt` · `python main.py` (F1–F9) · `python -m ops.headless` (window-less 5-trigger demo) · `python tests/run_all.py` · `python -m ops.gps_dropout --n 100` · `python drift_budget.py` · `python build_variant.py civilian --out dist`.
Name note: "Mode A/B" in the *brain* sense (key M) is unchanged; military/civilian axis is called **profile** (`profiles.py`).

## v4.2 — what changed
* **Product = core swarm OS + ONE profile + ONE sector.** `python build_variant.py civilian --sector railway --out dist --zip` ships only that sector's plugin, tests and docs; `_build_flags.SECTORS` locks it at run time. Sector list and the custom-AI lifecycle (when / where / how): see `docs/SECTORS.md` (vendor copy).
* **Evidence uplink** (`evidence.py`): photo/video of any anomaly or drone fault is stored on the drone and forwarded to the command center when in range (resumable, hash-verified).
* **Hardware layer** (`hw/`): MAVSDK flight bridge, UDP mesh (DAG gossip + last-gasp), YOLOv8 / optical-flow vision. Placement and honest limits: `docs/HARDWARE.md`; optional deps: `requirements-hw.txt`.
* **100-drone separation**: near-field repulsion, closing-speed clamp, staggered launch slots on 4 altitude layers, soft arena wall, arena scaling (`SWARMOS_SWARM_SIZE=100`). Gate: `python tests/smoke_separation100.py` and `python benchmark.py --swarm100`.
* **Wiring**: `main.py` / `benchmark.py` use `boids.py`, `network_emulation.py`, `px4_nav_bridge.py` (via `flight_wiring.py`); `formation_fallback.py` is secondary only.
* Containment: a tracker that drops below the low-battery threshold hands its slot over immediately (`TRACKER_RELIEF`).
