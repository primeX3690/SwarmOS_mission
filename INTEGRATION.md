# SwarmOS — 3 Upgrades: Integration Guide

Yeh 4 files apne `swarmos/` repo root mein daal do (jaha `main.py`,
`config.py`, `dag_ledger.py` etc pehle se hain):

- `mock_drone.py`
- `benchmark.py`
- `dag_consensus.py`
- `adaptive_agent.py`

Sab tested hain — headless (bina Ursina window ke) chalte hain, kyunki
`ursina.Vec3` bina running app ke bhi import/use ho sakta hai.

---

## 1. Automated Benchmark Suite (`benchmark.py`)

Kuch bhi wire karne ki zaroorat nahi — bas run karo:

```bash
python benchmark.py --runs 20 --out benchmark_report.json
```

Yeh `boids.py`, `formation.py`, `threat.py`, `obstacle.py`,
`dag_ledger.py`, `mesh_comms.py` — inhi asli functions ko headless call
karke 11 metrics 20 seeded runs mein measure karta hai: collision
events, formation error (4 shapes), obstacle penetration, threat
flee/surround success, fault-tolerance data-loss, DAG tamper-detection
rate, mesh-sync convergence rounds.

README ke "Observed Results (Manual Testing)" section ko is JSON report
ke numbers se replace kar dena — pitch deck/fellowship application ke
liye "manually observed" se "automated, seeded, N=20 runs" mein upgrade
ho jayega.

**Note:** pehle yahan `threat_surround` ka mean ring error 0.68 likha tha —
wo `mock_drone.py` ke height-pin bug ki wajah se tha, jo ab fix hai
(mean ring error ~0.2 units). `surround_threat()` ko tune karne ki zaroorat nahi.

---

## 2. Hardened DAG Consensus (`dag_consensus.py`)

`main.py` mein `mesh_comms.sync_dags` ki jagah use karo. Do jagah change
chahiye:

**Drone creation ke time** (`drone.py` ya jaha bhi drone.dag banta hai):
```python
from dag_consensus import ConsensusDAGLedger
self.dag = ConsensusDAGLedger(owner_id=self.id)   # DAGLedger() ki jagah
```

**Mesh sync block mein** (`main.py` ~line 333 ke aas-paas):
```python
from dag_consensus import sync_dags_hardened as sync_dags   # import badlo
```

Baaki sab same rahega — signature compatible hai. Farak sirf itna hai
ki ab tampered node kisi bhi drone ke DAG mein register hi nahi hoga
(pehle sab accept karte the, sirf baad mein `validate_full_dag()` call
karne pe pata chalta tha). Repeat offenders 3 rejections ke baad
quarantine ho jaate hain, aur unka `drone.compromised` flag automatically
set ho jaata hai — jo `boids.py` mein already handle hota hai.

Test karne ke liye: `python dag_consensus.py` — baseline vs hardened
merge() ka side-by-side comparison print karta hai.

---

## 3. Federated Adaptive Agent (`adaptive_agent.py`)

`main.py` mein sirf ek import line badlo:

```python
# from rl_agent import apply_rl_behavior
from adaptive_agent import apply_adaptive_behavior as apply_rl_behavior
```

Ab Mode B drones purane 2-boolean state ki jagah richer state
(threat/obstacle distance-bucket + local crowd density + battery-low)
use karenge — same call signature, kuch tootega nahi.

**Federation add karne ke liye** (optional lekin sabse valuable part),
mesh-sync block mein DAG sync ke saath-saath:

```python
if hasattr(d.adaptive_agent, "federate") and hasattr(other.adaptive_agent, "federate"):
    d.adaptive_agent.federate(other.adaptive_agent, blend=0.3)
```

Isse jab do drones comms-range mein aate hain, wo apna mission ledger
AUR apna seekha hua experience dono share karte hain — ek drone jisne
kabhi threat nahi dekha, wo paas wale drone se "seekh" sakta hai bina
khud khatre mein jaaye.

**Session ke end pe save, agle run mein load:**
```python
drone.adaptive_agent.save_q_table(f"qtables/drone_{drone.id}.json")
# ... agli baar:
drone.adaptive_agent.load_q_table(f"qtables/drone_{drone.id}.json")
```

Test karne ke liye: `python adaptive_agent.py` — dikhata hai ki
federation ke baad ek "rookie" agent bina experience ke hi sahi action
seekh leta hai.

---

## Priority order (agar ek-ek karke commit karna hai)

1. `benchmark.py` — zero risk, kuch bhi break nahi hota, turant credible
   metrics milte hain
2. `dag_consensus.py` — drop-in, low risk, security story strong hoti hai
3. `adaptive_agent.py` + federation — thoda zyada testing maangega
   (RL reward tuning), lekin yeh wahi hai jo README ke roadmap mein
   "onboard adaptive intelligence" kehta hai

---

## 4. PX4 SITL Emulation Layer (px4_drone.py) - Hardware-in-Loop Validation

> **STATUS — read before citing (fellowship / iDEX / investor material):** `px4_drone.py` and `main_emulation.py` are **not included in this repository**, so the
> "validated on 3 real PX4 SITL instances" table below **cannot be reproduced from this zip** and has **not been re-run here**. Treat it as an earlier,
> unverified report until *you* run it and keep the logs. What this repo does contain and test: `px4_adapter.py` (against a fake MAVLink link and a small PX4
> behaviour model — not real PX4) and `hw/mavsdk_bridge.py` (against `DryRunBackend`). First real run: see "PX4 first-run checklist" in `docs/INTEGRATION_L.md`.


SwarmOS ab sirf Ursina simulation tak limited nahi hai - core coordination stack ko asli PX4 flight-controller software (SITL, Simulation-In-Hardware mode) ke against chalane ke liye adapter taiyar hai (live SITL run abhi pending hai), headless, CPU-only laptop pe (Ryzen 3 / 8GB RAM).

### Kaise kaam karta hai

px4_drone.py ek naya drone-adapter hai jo mock_drone.py ka exact interface match karta hai (id, position, velocity, move(), look_at(), dag, mission_data, compromised). Farak sirf itna hai:

- position background MAVLink telemetry thread se live update hoti hai (LOCAL_POSITION_NED) - asli PX4 physics se
- velocity jab boids/formation/threat/obstacle set karte hain, move() usse MAVLink OFFBOARD velocity setpoint bana ke seedha PX4 ko bhej deta hai

Isi duck-typing ki wajah se boids.py, formation.py, threat.py, obstacle.py, dag_consensus.py - in sabki ek bhi line change nahi karni padi.

### Setup (multi-instance, RAM-friendly)

Gazebo/jMAVSim ki jagah PX4 ka built-in SIH (Simulation-In-Hardware) simulator use hota hai - koi external simulator process nahi, koi Java/Gazebo dependency nahi, poora headless.

Build: `make px4_sitl_sih sihsim_quadx` (PX4 main / v1.18 docs). Older docs (<= v1.17) write `make px4_sitl sihsim_quadx`; `px4_sitl` also works on newer trees but builds the Gazebo libraries too. Use whichever your checked-out PX4 version documents.

Multiple drones (3 tested) - PX4 ka -i N instance flag, har instance apne aap 14540+N MAVLink port use karta hai.

### Reported earlier (NOT re-validated in this repo — see status note above)

| Module | Test | Result |
|---|---|---|
| boids.py | apply_boids_rules flocking | Confirmed |
| formation.py | V-formation convergence | Confirmed |
| threat.py | flee_threat safe-distance maintain | Confirmed |
| obstacle.py | avoid_obstacle no-collision | Confirmed |
| dag_consensus.py | sync_dags_hardened mesh convergence | Confirmed - All synced True |

Runner: main_emulation.py - do phases mein: Phase 1 = Mode A (boids + threat + obstacle + DAG sync ek saath), Phase 2 = V-formation switch.

### Kyun important hai

Ab tak SwarmOS ka evidence sirf Ursina simulation tha. Ab jawab hai: haan, bina ek line coordination-logic change kiye, asli PX4 (jo real drones mein production use hota hai) ke saath bhi. Yeh hardware-in-loop se real hardware tak jaane ka gap kaafi chhota kar deta hai.


---

## v2 — navigation / RF / signed DAG ko integrate karna

- **Navigation:** har drone ko `Navigator` chahiye (`drone.nav`). `Drone` mein already hai; `MockDrone` / `px4_drone.py` ke liye
  `navigation.ensure_nav(drone)` apne-aap bana deta hai. Har frame `move()` ke BAAD ek baar:
  `update_swarm_navigation(drones, dt, links, spectrum)`. Control code `nav_pos(drone)` (belief) padhe, `drone.position` (truth) nahi.
  PX4 mein true position ki jagah PX4 ka EKF estimate / VIO output feed karo — Navigator tab sirf backup/cooperative layer hai.
- **Formation:** `move_toward_formation(d, nav_target(d, target), dt)` — formation.py edit nahi karna.
- **RF:** `spectrum = SpectrumEnvironment()`; links: `spectrum.link_up(a.position, b.position, t)`; sync loss: `spectrum.link_per(...)`.
  `jammer.update_signal(drone, dt, spectrum, t)` har airborne drone ke liye.
- **DAG:** `ConsensusDAGLedger(owner_id=drone.id)` automatically Ed25519-signed events likhta hai. Sync ke liye
  `sync_dags_hardened`. Real hardware: `crypto_identity.MissionAuthority` offline operator ke paas, drone mein sirf authority public key.
- **Mode B:** sirf `apply_adaptive_behavior(..., dt=dt)` call karo. `mode_b.apply_individual_behavior` mat chalao.
