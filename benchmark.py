"""
benchmark.py — SwarmOS Automated Benchmark Suite
==================================================
README mein likha tha: "A fully instrumented benchmark mode ... is
planned — see Roadmap." Yeh wahi hai.

Ab tak sab metrics README mein "Observed Results (Manual Testing)" ke
neeche the — ek insaan simulation dekh ke likh raha tha. Fellowship
reviewers ke liye woh weak evidence hai. Yeh script un exact cheezon ko
automated, repeatable, seeded runs mein measure karta hai — bina Ursina
window ke, CI mein bhi chal sakta hai (`python benchmark.py`).

IMPORTANT: Yeh koi naya "simulation" reimplement nahi karta — mock_drone.py
ke through wahi boids.py / formation.py / threat.py / obstacle.py /
dag_ledger.py / mesh_comms.py functions call karta hai jo main.py real-time
mein use karta hai. Isse benchmark numbers asli codebase ko reflect karte
hain, kisi separate "toy model" ko nahi.

Run:
    cd swarmos/           # apne actual repo root mein copy karke
    python benchmark.py --runs 20 --out benchmark_report.json

Output: printed summary table + JSON report (aggregated mean/std per metric).
"""
import argparse
import math
import json
import random
import statistics as stats
import sys
import time

from ursina import Vec3

sys.path.insert(0, ".")  # taaki repo root ke modules import ho sakein

from mock_drone import MockDrone
import boids
from boids import apply_boids_rules
try:                                   # PRIMARY: boids.py (formation API) ; SECONDARY: formation_fallback.py
    from boids import get_formation_offsets, rotate_offset, move_toward_formation
except ImportError:
    from formation_fallback import get_formation_offsets, rotate_offset, move_toward_formation
from threat import flee_threat, surround_threat
from obstacle import avoid_obstacle
from network_emulation import sync_dags, hacker_inject_fake_dag_node   # mesh primitives (mesh_comms.py replaced)
from dag_consensus import sync_dags_hardened, inject_forged_event

DT = 0.05
COLLISION_DIST = 0.5          # isse kam distance = collision maana jayega
COMMS_RADIUS = 8.0


def make_swarm(n, spawn_range=15, hardened=False):
    return [MockDrone(i, spawn_range=spawn_range, hardened=hardened) for i in range(n)]


# ---------------------------------------------------------------------
# 1. Collision avoidance (Mode A — Boids)
# ---------------------------------------------------------------------
def run_collision_test(n=15, steps=300, seed=0):
    """Collision = ek NAYA event jab do drones COLLISION_DIST se paas aate hain
    (frame-by-frame 'still touching' ko baar-baar count nahi karte — sirf
    onset, jaisa real crash-count hota)."""
    random.seed(seed)
    drones = make_swarm(n)
    currently_colliding = set()
    collision_events = 0
    min_dist_seen = float("inf")

    for _ in range(steps):
        for d in drones:
            apply_boids_rules(d, drones)
        for d in drones:
            d.move(DT)
        for i in range(len(drones)):
            for j in range(i + 1, len(drones)):
                pair = (i, j)
                dist = (drones[i].position - drones[j].position).length()
                min_dist_seen = min(min_dist_seen, dist)
                if dist < COLLISION_DIST:
                    if pair not in currently_colliding:
                        collision_events += 1
                        currently_colliding.add(pair)
                else:
                    currently_colliding.discard(pair)

    return {"collision_events": collision_events, "min_pairwise_distance": round(min_dist_seen, 3)}


# ---------------------------------------------------------------------
# 2. Formation convergence accuracy
# ---------------------------------------------------------------------
def run_formation_test(shape, n=15, steps=250, seed=0):
    random.seed(seed)
    drones = make_swarm(n, spawn_range=10)
    offsets = get_formation_offsets(shape, n)
    anchor = Vec3(0, 0, 0)
    heading = 0.0

    for _ in range(steps):
        for i, d in enumerate(drones):
            rx, rz = rotate_offset(offsets[i], heading)
            target = anchor + Vec3(rx, 0, rz)
            move_toward_formation(d, target, DT)
        anchor += Vec3(0.05, 0, 0.03) * DT * 20  # patrol drift, jaisa main.py mein
        heading += 0.01

    errors = []
    for i, d in enumerate(drones):
        rx, rz = rotate_offset(offsets[i], heading)
        target = anchor + Vec3(rx, 0, rz)
        errors.append((d.position - target).length())

    return {
        "shape": shape,
        "mean_position_error": round(stats.mean(errors), 4),
        "max_position_error": round(max(errors), 4),
    }


# ---------------------------------------------------------------------
# 3. Obstacle avoidance
# ---------------------------------------------------------------------
def run_obstacle_test(n=15, steps=300, seed=0):
    random.seed(seed)
    drones = make_swarm(n)
    obstacle_pos = Vec3(0, 3, 0)
    obstacle_radius = 3.0
    penetrations = 0
    min_dist = float("inf")

    for _ in range(steps):
        for d in drones:
            apply_boids_rules(d, drones)
            avoid_obstacle(d, obstacle_pos)
        for d in drones:
            d.move(DT)
            dist = (d.position - obstacle_pos).length()
            min_dist = min(min_dist, dist)
            if dist < obstacle_radius:
                penetrations += 1

    return {"obstacle_penetrations": penetrations, "min_distance_to_obstacle": round(min_dist, 3)}


# ---------------------------------------------------------------------
# 4. Threat response — flee & surround
# ---------------------------------------------------------------------
def run_threat_flee_test(n=15, steps=250, seed=0):
    random.seed(seed)
    drones = make_swarm(n, spawn_range=6)
    threat_pos = Vec3(0, 3, 0)
    threat_radius = 6.0

    for _ in range(steps):
        for d in drones:
            apply_boids_rules(d, drones)
            flee_threat(d, threat_pos)
        for d in drones:
            d.move(DT)

    outside = sum(1 for d in drones if (d.position - threat_pos).length() >= threat_radius)
    return {"drones_escaped": outside, "total": n, "escape_rate": round(outside / n, 3)}


def run_threat_surround_test(n=15, steps=250, seed=0):
    random.seed(seed)
    drones = make_swarm(n, spawn_range=10)
    threat_pos = Vec3(0, 3, 0)
    surround_radius = 5.0
    tolerance = 0.6

    for _ in range(steps):
        for i, d in enumerate(drones):
            surround_threat(d, threat_pos, i, n)
        for d in drones:
            d.move(DT)

    ring_errors = [abs((d.position - threat_pos).length() - surround_radius) for d in drones]
    converged = sum(1 for e in ring_errors if e <= tolerance)
    return {
        "drones_in_ring_tolerance": converged,
        "total": n,
        "mean_ring_error": round(stats.mean(ring_errors), 3),
    }


# ---------------------------------------------------------------------
# 5. Fault tolerance — unit loss + forced ledger sync (data survivability)
# ---------------------------------------------------------------------
def run_fault_tolerance_test(n=15, seed=0):
    random.seed(seed)
    drones = make_swarm(n)

    # thoda mission history har drone ko de do
    for step in range(5):
        for d in drones:
            d.dag.add_event(f"WAYPOINT_{step}_{d.id}")

    victim = random.choice(drones)
    nearest = min(
        (d for d in drones if d.id != victim.id),
        key=lambda d: (d.position - victim.position).length(),
    )

    events_before = victim.dag.size()
    sync_dags(victim, nearest)   # asli main.py jaisa hi force-sync-before-loss
    events_after_sync = nearest.dag.size()

    data_loss = max(0, events_before - events_after_sync)
    return {
        "victim_events_before_loss": events_before,
        "nearest_survivor_events_after_sync": events_after_sync,
        "mission_data_loss": data_loss,
    }


# ---------------------------------------------------------------------
# 6. DAG mesh — tamper handling
#    6a. BASELINE (blind merge): tampered node mesh mein phail jaata hai, baad mein pakda jaata hai.
#    6b. HARDENED (dag_consensus): tampered node door pe reject, attacker quarantine.
#    BUGFIX: pehle sirf 6a tha aur uska metric 'detection_rate' kehlata tha — jabki wo
#    'kitne nodes infect hue' ginta tha (infected DAG ko hi 'detected' maan raha tha). Ab
#    6a ko sahi naam diya gaya hai aur hardened path ka asli test (6b) add hua hai.
# ---------------------------------------------------------------------
def run_dag_hardened_rejection_test(n=8, seed=0, rounds=4):
    random.seed(seed)
    drones = make_swarm(n, hardened=True)

    for d in drones:
        d.dag.add_event(f"LAUNCH_{d.id}")

    attacker = drones[0]
    hacker_inject_fake_dag_node(attacker)

    for _ in range(rounds):
        for i in range(1, n):
            sync_dags_hardened(attacker, drones[i])

    honest = drones[1:]
    infected = sum(1 for d in honest if not d.dag.validate_full_dag())
    quarantined_by = sum(1 for d in honest if attacker.id in d.dag.quarantined)
    # honest drones ke beech sync ke baad data consistent rehna chahiye
    for i in range(len(honest)):
        for j in range(i + 1, len(honest)):
            sync_dags_hardened(honest[i], honest[j])
    honest_sizes = {d.dag.size() for d in honest}
    return {
        "honest_nodes": len(honest),
        "honest_nodes_infected": infected,
        "honest_nodes_that_quarantined_attacker": quarantined_by,
        "honest_ledgers_consistent": 1 if len(honest_sizes) == 1 else 0,
    }


def run_dag_tamper_detection_test(n=8, seed=0):
    random.seed(seed)
    drones = make_swarm(n)

    for d in drones:
        d.dag.add_event(f"LAUNCH_{d.id}")

    attacker = drones[0]
    hacker_inject_fake_dag_node(attacker)

    # mesh sync — tampered node poore swarm mein propagate hota hai
    for i in range(1, n):
        sync_dags(attacker, drones[i])

    # Baseline merge tamper ko accept kar leta hai; validate_full_dag() baad mein ise pakadta hai.
    infected = sum(1 for d in drones if not d.dag.validate_full_dag())
    return {
        "nodes_that_received_tampered_data": n,
        "nodes_flagged_by_post_hoc_validation": infected,
        "post_hoc_detection_rate": round(infected / n, 3),
    }


# ---------------------------------------------------------------------
# 6c. Forged event with a CORRECT hash (no private key) — the case a bare SHA-256 chain can't catch.
#     Baseline: accepted everywhere AND validate_full_dag() still says "valid".
#     Hardened (Ed25519 per-drone signatures): rejected at the door, attacker quarantined.
# ---------------------------------------------------------------------
def run_dag_forged_event_test(hardened, n=8, seed=0, rounds=4):
    random.seed(seed)
    drones = make_swarm(n, hardened=hardened)
    for d in drones:
        d.dag.add_event(f"LAUNCH_{d.id}")
    attacker = drones[0]
    forged = inject_forged_event(attacker)
    for _ in range(rounds):
        for i in range(1, n):
            if hardened:
                sync_dags_hardened(attacker, drones[i])
            else:
                attacker.dag.merge(drones[i].dag)
                drones[i].dag.merge(attacker.dag)
    honest = drones[1:]
    holding = sum(1 for d in honest if forged.id in d.dag.nodes)
    seen_valid = sum(1 for d in honest if forged.id in d.dag.nodes and d.dag.validate_full_dag())
    return {
        "honest_nodes": len(honest),
        "honest_nodes_holding_forged_event": holding,
        "forged_event_passes_validation": seen_valid,
        "forged_event_acceptance_rate": round(holding / len(honest), 3),
    }


# ---------------------------------------------------------------------
# 7. Mesh sync convergence speed (comms-radius limited)
# ---------------------------------------------------------------------
def run_mesh_convergence_test(n=15, seed=0, max_rounds=30):
    random.seed(seed)
    drones = make_swarm(n, spawn_range=6)  # sab COMMS_RADIUS ke andar spawn

    for d in drones:
        d.dag.add_event(f"LOCAL_EVENT_{d.id}")

    total_expected = sum(d.dag.size() for d in drones) - (n - 1)  # genesis overlap adjust

    for round_num in range(1, max_rounds + 1):
        for i in range(n):
            for j in range(i + 1, n):
                if (drones[i].position - drones[j].position).length() <= COMMS_RADIUS:
                    sync_dags(drones[i], drones[j])
        sizes = {d.dag.size() for d in drones}
        if len(sizes) == 1:
            return {"rounds_to_full_consensus": round_num, "final_ledger_size": sizes.pop()}

    return {"rounds_to_full_consensus": None, "note": "did not converge within max_rounds"}


# ---------------------------------------------------------------------
# 8. 100-DRONE minimum separation (v4.2 gate: min >= 1.2 m, zero near-miss < 1.0 m)
#    Scenario = staggered pad launch -> climb -> flocking while following a square patrol path with SHARP 90-degree
#    corners (corner-turn stagger) -> hold. 3-D pairwise distance measured every step between all airborne drones.
#    mode='legacy'  : random spawn / random 0-2 s delay / random heights / old far-field-only separation (the 'before')
#    mode='staggered': launch_slot() pads+layers+waves, near-field repulsion + closing clamp, corner stagger (the 'after')
# ---------------------------------------------------------------------
class _LaunchDrone(MockDrone):
    """MockDrone + grounded/takeoff/flying states (same constants as drone.py)."""
    def __init__(self, i, n, mode):
        super().__init__(i, spawn_range=1, hardened=False)
        from config import TAKEOFF_SPEED, arena_size
        GROUND_SIZE = arena_size(n)
        self.takeoff_speed = TAKEOFF_SPEED
        self.half = GROUND_SIZE / 2.0
        self.slot = i
        self.wp_state = {}
        self.wp_i = 0
        if mode == 'staggered':
            s = boids.launch_slot(i, n, exit_heading=(-1.0, -1.0))     # mission launch toward waypoint 0
            self.target_flight_height = s['height']
            self.position = Vec3(s['pad'][0], 0.3, s['pad'][1])
            self.delay = s['delay']
            self.velocity = Vec3(s['heading'][0], 0, s['heading'][1]) * 4.0
        else:
            self.position = Vec3(random.uniform(-self.half, self.half), 0.3, random.uniform(-self.half, self.half))
            self.delay = random.uniform(0, 2.0)
            ang = random.uniform(0, 2 * math.pi)
            self.velocity = Vec3(math.cos(ang), 0, math.sin(ang)) * 4.0
        self.state = 'grounded'

    def step_state(self, dt):
        if self.state == 'grounded':
            self.delay -= dt
            if self.delay <= 0:
                self.state = 'takeoff'
        elif self.state == 'takeoff':
            self.position.y += self.takeoff_speed * dt
            if self.position.y >= self.target_flight_height:
                self.position.y = self.target_flight_height
                self.state = 'flying'

    def move(self, dt, wind_force=None):
        if self.state != 'flying':
            return
        self.position += self.velocity * dt
        if wind_force is not None:
            self.position += wind_force * dt * 0.1
        self.position.y = self.target_flight_height
        h = self.half                                   # same boundary bounce as drone.py
        if self.position.x > h: self.position.x = h; self.velocity.x = -abs(self.velocity.x)
        if self.position.x < -h: self.position.x = -h; self.velocity.x = abs(self.velocity.x)
        if self.position.z > h: self.position.z = h; self.velocity.z = -abs(self.velocity.z)
        if self.position.z < -h: self.position.z = -h; self.velocity.z = abs(self.velocity.z)


def run_swarm100_test(n=100, seed=0, mode='staggered', fly_s=45.0):
    random.seed(seed)
    from config import MIN_SEPARATION_M, NEAR_MISS_M
    boids.HARD_SEPARATION = (mode == 'staggered')
    boids.set_arena(n, by_count=True)
    try:
        drones = [_LaunchDrone(i, n, mode) for i in range(n)]
        from config import arena_size, BOUNDARY_MARGIN_M
        cols = math.ceil(math.sqrt(n)); lane_half = (cols - 1) / 2.0 * 2.5
        hp = max(4.0, arena_size(n) / 2.0 - BOUNDARY_MARGIN_M - lane_half - 1.0)
        square = [(-hp, -hp), (hp, -hp), (hp, hp), (-hp, hp)]   # sharp 90-degree corners
        offs = get_formation_offsets('grid', n)                         # per-drone lane offset: swarm never funnels to ONE point
        for d in drones:
            d.lane = (offs[d.id].x, offs[d.id].z)
        steps = int((boids_launch_end(n, mode) + fly_s) / DT)
        min_d, near_miss_pairs, below_req_steps = float('inf'), set(), 0
        for _ in range(steps):
            for d in drones:
                d.step_state(DT)
            flying = [d for d in drones if d.state == 'flying']
            for d in flying:
                wp = square[d.wp_i % 4]
                if mode == 'staggered':
                    wp = (wp[0] + d.lane[0], wp[1] + d.lane[1])
                    if boids.steer_to_waypoint(d, wp, DT, slot=d.slot, state=d.wp_state, weight=0.35):
                        d.wp_i += 1
                else:                                              # legacy: plain goal pull, instant turn at the corner
                    dx, dz = wp[0] - d.position.x, wp[1] - d.position.z
                    dist = math.hypot(dx, dz)
                    if dist < 3.0:
                        d.wp_i += 1
                    elif dist > 1e-6:
                        d.velocity = Vec3(d.velocity.x * 0.65 + dx / dist * 4.0 * 0.35, 0, d.velocity.z * 0.65 + dz / dist * 4.0 * 0.35)
            for d in flying:
                apply_boids_rules(d, drones)
            for d in drones:
                d.move(DT)
            air = [d for d in drones if d.state in ('takeoff', 'flying')]
            step_min = float('inf')
            for i in range(len(air)):
                pi = air[i].position
                for j in range(i + 1, len(air)):
                    pj = air[j].position
                    if abs(pi.x - pj.x) > 3.0 or abs(pi.z - pj.z) > 3.0:
                        continue
                    dd = (pi - pj).length()
                    step_min = min(step_min, dd)
                    if dd < NEAR_MISS_M:
                        near_miss_pairs.add((air[i].id, air[j].id))
            min_d = min(min_d, step_min)
            if step_min < MIN_SEPARATION_M:
                below_req_steps += 1
        return {"drones": n, "min_pairwise_distance": round(min_d, 3), "near_miss_pairs_below_1m": len(near_miss_pairs),
                "steps_below_1_2m": below_req_steps, "meets_1_2m_requirement": 1 if min_d >= MIN_SEPARATION_M else 0}
    finally:
        boids.HARD_SEPARATION = True
        boids.set_arena(config_swarm_arena())


def config_swarm_arena():
    import config
    return config.GROUND_SIZE


def boids_launch_end(n, mode):
    if mode == 'staggered':
        return max(boids.launch_slot(k, n, exit_heading=(-1.0, -1.0))['delay'] for k in range(n)) + 14.0     # last drone's delay + climb to its layer
    return 2.0 + 14.0


# ---------------------------------------------------------------------
# Aggregation + report
# ---------------------------------------------------------------------
TESTS = {
    "collision_avoidance": lambda seed: run_collision_test(seed=seed),
    "formation_grid": lambda seed: run_formation_test("grid", seed=seed),
    "formation_circle": lambda seed: run_formation_test("circle", seed=seed),
    "formation_v": lambda seed: run_formation_test("v", seed=seed),
    "formation_expanding_square": lambda seed: run_formation_test("expanding_square", seed=seed),
    "obstacle_avoidance": lambda seed: run_obstacle_test(seed=seed),
    "threat_flee": lambda seed: run_threat_flee_test(seed=seed),
    "threat_surround": lambda seed: run_threat_surround_test(seed=seed),
    "fault_tolerance": lambda seed: run_fault_tolerance_test(seed=seed),
    "dag_tamper_baseline_blind_merge": lambda seed: run_dag_tamper_detection_test(seed=seed),
    "dag_tamper_hardened_rejection": lambda seed: run_dag_hardened_rejection_test(seed=seed),
    "dag_forged_event_baseline_hash_only": lambda seed: run_dag_forged_event_test(False, seed=seed),
    "dag_forged_event_hardened_signed": lambda seed: run_dag_forged_event_test(True, seed=seed),
    "mesh_sync_convergence": lambda seed: run_mesh_convergence_test(seed=seed),
}
SWARM100_TESTS = {
    "swarm100_legacy_before": lambda seed: run_swarm100_test(100, seed, mode="legacy"),
    "swarm100_staggered_after": lambda seed: run_swarm100_test(100, seed, mode="staggered"),
}


def aggregate(results_per_run):
    """List of dicts (same keys) -> {key: {mean, stdev, min, max}} for numeric fields."""
    keys = results_per_run[0].keys()
    agg = {}
    for k in keys:
        vals = [r[k] for r in results_per_run if isinstance(r.get(k), (int, float))]
        if vals:
            agg[k] = {
                "mean": round(stats.mean(vals), 4),
                "stdev": round(stats.stdev(vals), 4) if len(vals) > 1 else 0.0,
                "min": min(vals),
                "max": max(vals),
            }
        else:
            agg[k] = [r.get(k) for r in results_per_run]
    return agg


def main():
    parser = argparse.ArgumentParser(description="SwarmOS automated benchmark suite")
    parser.add_argument("--runs", type=int, default=10, help="trials per test")
    parser.add_argument("--out", type=str, default="benchmark_report.json")
    parser.add_argument("--swarm100", action="store_true", help="run ONLY the 100-drone separation gate (before/after)")
    parser.add_argument("--no-swarm100", action="store_true", help="skip the 100-drone gate")
    args = parser.parse_args()
    tests = dict(SWARM100_TESTS) if args.swarm100 else (dict(TESTS) if args.no_swarm100 else {**TESTS, **SWARM100_TESTS})

    report = {"generated_at": time.strftime("%Y-%m-%d %H:%M:%S"), "runs_per_test": args.runs, "results": {}}

    print(f"\nSwarmOS Automated Benchmark — {args.runs} runs per test\n" + "=" * 55)

    for name, fn in tests.items():
        run_results = [fn(seed) for seed in range(args.runs)]
        agg = aggregate(run_results)
        report["results"][name] = agg

        print(f"\n[{name}]")
        for k, v in agg.items():
            if isinstance(v, dict):
                print(f"  {k:35s} mean={v['mean']:<10} stdev={v['stdev']:<8} "
                      f"min={v['min']:<8} max={v['max']}")
            else:
                print(f"  {k:35s} {v}")

    with open(args.out, "w") as f:
        json.dump(report, f, indent=2)

    print(f"\nFull report saved to {args.out}\n")


if __name__ == "__main__":
    main()