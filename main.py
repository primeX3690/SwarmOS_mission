# ============================================
# main.py — SwarmOS live 3D simulation (Ursina)
# ============================================
# Bugfix pass (is file mein jo sahi kiya gaya):
#  1. Ursina() app ab SABSE PEHLE banta hai — pehle jammer Entity app se pehle ban rahi thi.
#  2. Heatmap / battery / network.process / security-label wala poora block update() se
#     bahar (column 0 pe) tha — matlab DAG sync (network.process) aur battery drain kabhi
#     chalte hi nahi the. Ab sab update() ke andar hai.
#  3. `bATTERY_LOW_THRESHOLD` typo (NameError) theek kiya.
#  4. Dead 'RTH' block hataya (d.takeoff_position / d.speed exist hi nahi karte; state
#     naam bhi 'rth' hai) — RTH Drone.move() handle karta hai.
#  5. window.color do baar set hota tha, dusra (0-255 values) poora white kar deta tha.
#  6. Jammer ka visual (0,0,0 pe, radius 5) aur logic (JAMMER_POSITION, radius 7) alag the.
#  7. 'L' (landing) key bhi reactivation list mein thi — landing dobara dabane par cancel ho jaati thi.
#  8. Compromised drone ka red color / label har frame overwrite ho jaata tha.
#  9. Comm-lines har frame 100+ Entity ban/destroy hote the — ab ek hi Mesh entity.
# 10. DAG integrity (validate_full_dag) har frame har drone pe chalta tha — ab sync tick pe.
# 11. 'K' (kill) ke baad dead drone ke pending network syncs bhi chalte the — ab purge hote hain.
# --- Design-gap pass (2nd) ---
# 13. GNSS-denied ab real hai: navigation.py Kalman belief se RTH/obstacle/threat/formation/RL chalte hain.
# 14. Jammer: spectrum.py — link budget, shared-key FHSS, spot/sweep/barrage/follower jammer, AFH;
#     jammed links band (mesh sync, cooperative ranging, comm-lines). 'U' key jammer type cycle karta hai.
# 15. DAG events Ed25519-signed (crypto_identity.py); 'J' ab sahi-hash-wali FORGED event inject karta hai.
# 16. physics.apply_gravity_correction (vertical thrust dynamics) + apply_sensor_noise ab wired hain.
# 17. Mode B: sirf adaptive agent velocity set karta hai (mode_b.py random-walk ab call nahi hota).
# 12. Mode B 'visited_new' heatmap ON hone par hi kaam karta tha, 'J' dobara dabane par
#     jammer band nahi hota tha, threat-pulse time.dt (~0.016) se chalta tha (pulse nahi hota tha).

import math
import os
import random
import time as pytime

from ursina import (
    Ursina, Entity, EditorCamera, Text, color, camera, window, time, Vec3, destroy, Mesh, invoke,
)

from config import (
    SWARM_SIZE, GROUND_SIZE, MODE_A_COLOR, MODE_B_COLOR, OBSTACLE_POSITION, THREAT_POSITION,
    WIND_CHANGE_INTERVAL, BATTERY_DRAIN_RATE, BATTERY_LOW_THRESHOLD,
    NETWORK_LATENCY_MIN, NETWORK_LATENCY_MAX, PACKET_LOSS_CHANCE,
    COMMS_RADIUS, SYNC_INTERVAL, HEATMAP_DECAY_PER_SEC,
)
from config import MAX_SIM_DT, JAMMER_MODES
from physics import WindField, drain_battery
from adaptive_agent import apply_adaptive_behavior as apply_rl_behavior
from dag_consensus import sync_dags_hardened as sync_dags, inject_forged_event
from navigation import update_swarm_navigation, nav_pos, nav_target
from spectrum import SpectrumEnvironment
from network_emulation import NetworkEmulator
import boids
from boids import apply_boids_rules, apply_stigmergy_avoidance
try:
    # PRIMARY: formation geometry/controller lives in boids.py (navigation.py supplies the belief via nav_target/nav_pos)
    from boids import get_formation_offsets, rotate_offset, move_toward_formation
except ImportError:
    # SECONDARY safety net only
    from formation_fallback import get_formation_offsets, rotate_offset, move_toward_formation
from heatmap import (
    GRID_RESOLUTION, create_heatmap_grid, record_visit, decay_visits, render_heatmap, cell_index,
)
from drone import Drone
from flight_wiring import PX4Shadow           # PRIMARY PX4 path: px4_nav_bridge.py (px4_drone.py does not exist)
from obstacle import create_obstacle, avoid_obstacle, deflect_target
from threat import create_threat, flee_threat, surround_threat
from jammer import create_jammer_zone, update_signal
from ops.ursina_bridge import OpsOverlay      # v3: mission-ops overlay (F1-F9), see ops/ursina_bridge.py
from ops.keymap import legend_lines


# ------------------------------------------------
# App + window  (BUGFIX: Entity banane se PEHLE Ursina())
# ------------------------------------------------
app = Ursina(vsync=False)
# ROOT CAUSE of the F5-F9 'screen jumps to corner / nothing shows' bug: Ursina's built-in HotReloader (development mode) owns
# F5=reload code, F6=textures, F7=models, F8=shaders, F9=toggle hot-reload; it re-runs the script and shrinks/moves the window
# ('set size to (768,432)', 'reloaded in:'). Our F1-F9 mission keys clash with it, so switch it off.
try:
    from ursina import application
    _hr = getattr(application, 'hot_reloader', None)
except ImportError:      # headless test stub
    _hr = None
if _hr is not None:
    _hr.enabled = False
    _hr.hotkeys = {}
window.title = "SwarmOS — Collective vs Individual Intelligence"
window.color = color.rgb32(10, 12, 20)
window.fps_counter.enabled = True

ground = Entity(
    model='plane',
    scale=(GROUND_SIZE, 1, GROUND_SIZE),
    color=color.rgb32(18, 22, 32),
    unlit=True,
)

editor_cam = EditorCamera()
camera.position = (0, 28, -18)
camera.rotation_x = 55
camera.fov = 80

heatmap_cells, heatmap_visits, heatmap_cell_size = create_heatmap_grid()
heatmap_on = False

obstacle_entity = create_obstacle()
threat_entity = create_threat()
obstacle_entity.enabled = False
threat_entity.enabled = False

# Jammer: visual ab logic wali position/radius se match karta hai (jammer.py)
jammer_zone = create_jammer_zone()
jammer_zone.enabled = False
jammer_zone.render_queue = 1
jammer_level = Text(
    text='JAMMER ZONE',
    position=(0, 0.6, 0),
    scale=5,
    color=color.red,
    origin=(0, 0),
    parent=jammer_zone,
    billboard=True,
)
spectrum = SpectrumEnvironment()   # RF link budget + FHSS + jammer (jammer.active = 'J' key)
sim_time = 0.0
nav_stats = {'mean_err': 0.0, 'max_err': 0.0, 'gnss': 0, 'denied': 0, 'jammed': 0}
show_nav_ghosts = False

network = NetworkEmulator()          # PRIMARY mesh-comms emulation (mesh_comms.py does not exist; sync primitives live in network_emulation.py)

# ------------------------------------------------
# Swarm spawn
# ------------------------------------------------
drones = [Drone(i, swarm_size=SWARM_SIZE) for i in range(SWARM_SIZE)]
boids.set_arena(GROUND_SIZE)         # soft-wall + hard-bounce use the same arena edge (config.GROUND_SIZE scales with SWARM_SIZE)
px4_shadow = PX4Shadow(drones[0])
mission_start_time = pytime.time()
last_known_elapsed = 0.0
wind = WindField()

# ------------------------------------------------
# State
# ------------------------------------------------
current_mode = 'A'           # 'A' = collective, 'B' = individual
formation_mode = False
current_formation = 'grid'
formation_offsets = []

patrol_angle = 0.0
patrol_radius = 12
patrol_speed = 0.4

obstacle_on = False
threat_state = 'off'         # 'off', 'flee', 'surround'

sync_timer = 0
dag_nodes = 0
dag_status = "VALID"

# ------------------------------------------------
# HUD
# ------------------------------------------------
mode_label = Text(text="MODE A — Collective Brain (Boids)", position=(-0.85, 0.45), scale=1.3, color=color.cyan)
info_label = Text(
    text="M=Mode 1-4=Formation O=Obstacle T=Flee Y=Surround K=Kill H=Heatmap L=Land J=Jammer U=JamType G=GNSS E=NavError C=Camera P=14-point proof",
    position=(-0.85, 0.40), scale=0.7, color=color.white,
)
fkeys_label = Text(
    text="\n".join(legend_lines()),
    position=(-0.85, -0.46), scale=0.55, color=color.yellow,
)
count_label = Text(text=f"Active Drones: {len(drones)}", position=(-0.85, 0.36), scale=0.8, color=color.light_gray)
status_label = Text(text="Obstacle: OFF | Threat: OFF", position=(-0.85, 0.32), scale=0.8, color=color.orange)
ledger_label = Text(text="Mesh Ledger: syncing...", position=(-0.85, 0.28), scale=0.75, color=color.lime)
network_label = Text(text="Network: 100% reliable", position=(-0.85, 0.24), scale=0.75, color=color.orange)
security_label = Text(text="Compromised Units: 0", position=(-0.85, 0.20), scale=0.75, color=color.red)
rf_label = Text(text="RF: -", position=(-0.85, 0.16), scale=0.75, color=color.azure)
nav_label = Text(text="NAV: -", position=(-0.85, 0.12), scale=0.75, color=color.yellow)
ops_label = Text(text="", position=(-0.85, 0.06), scale=0.7, color=color.lime)     # v3 ops HUD (F1-F9)
proof_label = Text(text="", position=(0.15, 0.34), scale=0.75, color=color.white, background=True)
proof_label.enabled = False
notification_label = Text(text="", position=(0, -0.3, 0), origin=(0, 0), scale=1.4, color=color.yellow, background=True)
threat_alert = Text(text="", position=(-0.15, 0.48), scale=1.5, color=color.red, origin=(0, 0))

# live comm-links: ab ek hi Mesh entity (pehle har link ke liye alag Entity banti/destroy hoti thi)
comm_mesh_entity = Entity(color=color.rgba(0, 1, 100 / 255, 0.47))
comm_mesh_entity.enabled = False
nav_ghost_entity = Entity(color=color.rgba(1, 1, 0, 0.8))   # true -> believed position lines ('E' key)
nav_ghost_entity.enabled = False


def _camera_follow(dt):
    """Smoothly move the camera to ops.frame_request = (cx, cz, h): F1/F9/C keys frame the whole mission area
    (before: fixed camera, so the swarm drifted into a screen corner)."""
    req = ops.frame_request
    if req is None:
        return
    cx, cz, h = req
    k = min(1.0, dt * 4.0)
    tgt_local = Vec3(0, h, -h * 0.64)
    editor_cam.position = editor_cam.position + (Vec3(cx, 0, cz) - editor_cam.position) * k
    camera.position = camera.position + (tgt_local - camera.position) * k
    camera.rotation_x = camera.rotation_x + (55 - camera.rotation_x) * k
    if (Vec3(cx, 0, cz) - editor_cam.position).length() < 0.05 and (tgt_local - camera.position).length() < 0.05:
        ops.frame_request = None


def show_notification(message):
    notification_label.text = message
    notification_label.color = color.red
    invoke(clear_notification, delay=2.5)


def clear_notification():
    notification_label.text = ""


def sync_and_learn(drone_a, drone_b):
    sync_dags(drone_a, drone_b)
    if getattr(drone_a, "adaptive_agent", None) is not None and getattr(drone_b, "adaptive_agent", None) is not None:
        drone_a.adaptive_agent.federate(drone_b.adaptive_agent, blend=0.3)


def log_mission_event(event):
    """Mission event ko ek healthy udte drone ke DAG mein likho — mesh sync se baaki swarm
    tak failta hai. (Pehle DAG mein genesis ke alawa kuch likha hi nahi jaata tha.)"""
    candidates = [d for d in drones if d.state == 'flying' and not d.compromised]
    if candidates:
        random.choice(candidates).dag.add_event(event)


def mark_compromised(d):
    d.compromised = True
    d.color = color.rgba(1, 0, 0, 1)
    d.scale = (0.6, 0.25, 0.9)


def run_integrity_checks():
    """Sync tick pe chalta hai (har frame nahi): DAG hash-validation + quarantine visuals."""
    global dag_nodes, dag_status
    for d in drones:
        if not d.compromised and not d.dag.validate_full_dag():
            mark_compromised(d)
        elif d.compromised:
            mark_compromised(d)   # quarantine (sync se aaya) ho ya local tamper — visual consistent rakho
    healthy = [d for d in drones if not d.compromised] or drones
    largest = max(healthy, key=lambda d: d.dag.size())
    dag_nodes = largest.dag.size()
    dag_status = "VALID" if largest.dag.validate_full_dag() else "TAMPERED"


def compute_links(t):
    """Comms-up drone pairs. Ab sirf distance nahi: neighbour-discovery range (COMMS_RADIUS) AUR
    RF link (current hop channel pe SINR, jammer ke saath) dono up hone chahiye — jammed drone
    ka comms band ho jaata hai."""
    links = []
    n = len(drones)
    for i in range(n):
        for j in range(i + 1, n):
            a, b = drones[i], drones[j]
            if (a.position - b.position).length() < COMMS_RADIUS and spectrum.link_up(a.position, b.position, t):
                links.append((i, j))
    return links


def link_still_up(a, b):
    return spectrum.link_up(a.position, b.position, sim_time)


def draw_nav_ghosts():
    if not show_nav_ghosts:
        nav_ghost_entity.enabled = False
        return
    verts = []
    for d in drones:
        if d.state == 'flying' and d.nav_error > 0.3:
            verts.append(d.position)
            verts.append(nav_pos(d))
    if not verts:
        nav_ghost_entity.enabled = False
        return
    nav_ghost_entity.model = Mesh(vertices=verts, mode='line', thickness=3)
    nav_ghost_entity.enabled = True


def draw_links(links):
    if not links:
        comm_mesh_entity.enabled = False
        return
    verts = []
    for i, j in links:
        verts.append(drones[i].position)
        verts.append(drones[j].position)
    comm_mesh_entity.model = Mesh(vertices=verts, mode='line', thickness=2)
    comm_mesh_entity.enabled = True


# ------------------------------------------------
# Main update loop
# ------------------------------------------------
def _ops_threat_visual(pos):
    if pos is None:
        threat_entity.enabled = False
    else:
        threat_entity.enabled = True
        threat_entity.position = Vec3(pos[0], 1, pos[1])


def _ops_marker(pos, kind=''):
    from evidence import CRITICAL_KINDS
    m = Entity(model='cube', color=color.red if kind in CRITICAL_KINDS else color.orange,
               scale=0.6, position=Vec3(pos[0], 0.3, pos[1]))
    if kind:                                   # floating label; kuch fail ho to marker phir bhi dikhta rahe
        try:
            Text(text=kind.replace('_', ' '), parent=m, y=3, scale=10, billboard=True, origin=(0, 0), color=color.white)
        except Exception:
            pass


def _ops_on_kill(victim):
    network.drop_drone(victim)
    if victim in drones:
        drones.remove(victim)
    destroy(victim)
    count_label.text = f"Active Drones: {len(drones)}"


ops = OpsOverlay(drones, show_notification, log_mission_event, hud_label=ops_label,
                 threat_visual=_ops_threat_visual, spawn_marker=_ops_marker, on_kill=_ops_on_kill,
                 key_legend_label=fkeys_label)

gcs_telemetry = None
if os.environ.get('SWARMOS_GCS_URL'):
    from gcs_dashboard.publisher import TelemetryPublisher

    gcs_telemetry = TelemetryPublisher(os.environ['SWARMOS_GCS_URL'])


def update():
    global formation_offsets, patrol_angle, sync_timer, last_known_elapsed, sim_time, nav_stats

    dt = min(time.dt, MAX_SIM_DT)     # frame-hitch pe physics/filters explode na karein
    sim_time += dt
    _camera_follow(dt)
    wind.update(dt, WIND_CHANGE_INTERVAL)
    wind_force = wind.get_force()

    # Threat alert — pulsing effect (BUGFIX: pehle time.dt use hota tha jo ~0.016 hai, pulse nahi hota tha)
    if threat_state != 'off':
        pulse = abs(math.sin(pytime.time() * 5))
        threat_alert.text = f" !! THREAT DETECTED — Mode: {threat_state.upper()}"
        threat_alert.color = color.rgba(1, 30 / 255, 30 / 255, 0.6 + pulse * 0.4)
        threat_entity.scale = 1.2 + pulse * 0.4
    else:
        threat_alert.text = ""

    if ops.active:                    # v3: decentralized mission ops drive the swarm (F1); Mode A/B + formation keys pause
        ops.pre(dt)
        for d in drones:
            d.move(dt, wind_force)
    elif formation_mode:
        if not formation_offsets or len(formation_offsets) != len(drones):
            formation_offsets = get_formation_offsets(current_formation, len(drones))

        patrol_angle += patrol_speed * dt
        anchor_pos = Vec3(math.cos(patrol_angle) * patrol_radius, 4, math.sin(patrol_angle) * patrol_radius)
        heading = patrol_angle + math.pi / 2

        for i, d in enumerate(drones):
            if d.state != 'flying':
                d.move(dt, wind_force)
                continue

            rx, rz = rotate_offset(formation_offsets[i], heading)
            target = anchor_pos + Vec3(rx, 0, rz)    # world-frame slot
            if obstacle_on:
                # BUGFIX: formation slot obstacle ke andar ho to bahar dhakelo (pehle '+30% velocity' hack tha)
                target = deflect_target(target, Vec3(*OBSTACLE_POSITION))
            # drone apne BELIEF se slot ki taraf jaata hai (formation.py ko edit kiye bina)
            move_toward_formation(d, nav_target(d, target), dt)
            if obstacle_on:
                before = Vec3(d.velocity.x, d.velocity.y, d.velocity.z)
                avoid_obstacle(d, Vec3(*OBSTACLE_POSITION))
                push = d.velocity - before
                d.position += push * dt
                d.velocity = before
    else:
        for idx, d in enumerate(drones):
            if d.state != 'flying':
                d.move(dt, wind_force)
                continue

            if current_mode == 'A':
                apply_boids_rules(d, drones)
                apply_stigmergy_avoidance(d, heatmap_visits, heatmap_cell_size, GRID_RESOLUTION)
                boids.safety_pass(d, drones)         # final separation guard AFTER stigmergy (it changes velocity)
                if not d.compromised:
                    d.color = color.rgba(*MODE_A_COLOR)
            else:
                # Mode B: SINGLE planner = adaptive Q-learning agent (random-walk mode_b ab nahi)
                threat_pos_vec = Vec3(*THREAT_POSITION) if threat_state != 'off' else None
                obstacle_pos_vec = Vec3(*OBSTACLE_POSITION) if obstacle_on else None

                believed = nav_pos(d)
                cell = cell_index(believed.x, believed.z, heatmap_cell_size)
                visited_new = cell is not None and heatmap_visits.get(cell, 0) < 0.5

                apply_rl_behavior(
                    d, threat_pos_vec, obstacle_pos_vec,
                    threat_state != 'off', obstacle_on, visited_new,
                    all_drones=drones, dt=dt,
                )
                if not d.compromised:
                    d.color = color.rgba(*MODE_B_COLOR)

            if obstacle_on:
                avoid_obstacle(d, Vec3(*OBSTACLE_POSITION))
            if threat_state == 'flee':
                flee_threat(d, Vec3(*THREAT_POSITION))
            elif threat_state == 'surround':
                surround_threat(d, Vec3(*THREAT_POSITION), idx, len(drones))

            d.move(dt, wind_force)

    # --- Coverage / stigmergy: visits hamesha record hote hain (display ON ho ya OFF),
    #     aur pheromone ki tarah decay hote hain ---
    for d in drones:
        if d.state == 'flying':
            record_visit(d.position, heatmap_visits, heatmap_cell_size)
    decay_visits(heatmap_visits, dt, HEATMAP_DECAY_PER_SEC)
    if heatmap_on:
        render_heatmap(heatmap_cells, heatmap_visits)

    # --- Mesh links (RF-aware) -> navigation -> signal ---
    links = compute_links(sim_time)
    draw_links(links)

    nav_stats = update_swarm_navigation(drones, dt, links, spectrum)
    if drones:
        if px4_shadow.drone not in drones:
            px4_shadow.bind(drones[0])
        px4_shadow.step(dt, gnss_ok=not (drones[0].gnss_denied or drones[0].gnss_jammed))
    if ops.active:
        ops.post(dt)
    draw_nav_ghosts()

    for d in drones:
        if d.state in ('takeoff', 'flying', 'rth', 'landing'):
            update_signal(d, dt, spectrum, sim_time)
        drain_battery(d, dt, BATTERY_DRAIN_RATE)
        if d.battery <= BATTERY_LOW_THRESHOLD and d.state == 'flying':
            d.start_rth()

    if gcs_telemetry is not None:
        default_mode = (
            'LINK_ACTIVE' if ops.engine is None or ops.engine.ground_link_up
            else 'EDGE_AUTONOMOUS'
        )
        gcs_telemetry.submit(drones, default_mode)

    sync_timer += 1
    if sync_timer >= SYNC_INTERVAL:
        sync_timer = 0
        for i, j in links:
            per = spectrum.link_per(drones[i].position, drones[j].position, sim_time)
            loss = 1.0 - (1.0 - PACKET_LOSS_CHANCE) * (1.0 - per)     # base loss + RF (SINR) loss
            network.request_sync(
                drones[i], drones[j],
                NETWORK_LATENCY_MIN, NETWORK_LATENCY_MAX, loss,
            )
        run_integrity_checks()

    # BUGFIX: ye pehle update() se bahar tha, isliye kabhi chalta hi nahi tha
    network.process(sync_and_learn, link_ok=link_still_up)

    # --- HUD ---
    if any(d.state == 'flying' for d in drones):
        last_known_elapsed = round(pytime.time() - mission_start_time, 1)
    ledger_label.text = f"DAG Ledger: {dag_nodes} nodes | Status: {dag_status} | T+{last_known_elapsed}s"
    network_label.text = f"Network: {network.get_reliability_percent()}% reliable | Pending: {len(network.pending)}"
    security_label.text = f"Compromised Units: {sum(1 for d in drones if d.compromised)}"
    jam = spectrum.jammer
    rf_label.text = (
        f"RF: hop ch{spectrum.hop_channel(sim_time)} | blacklist {spectrum.blacklisted(sim_time)} | "
        f"jammer {'ON ' + jam.mode.upper() if jam.active else 'OFF'} | links up {len(links)}"
    )
    nav_label.text = (
        f"NAV: err mean {nav_stats['mean_err']:.2f}m max {nav_stats['max_err']:.2f}m | "
        f"GNSS {nav_stats['gnss']}/{len(drones)} (jammed {nav_stats['jammed']}) | " + (px4_shadow.label() if drones else "")
    )


def engage_formation(shape, label_text, note):
    global formation_mode, current_formation, formation_offsets
    formation_mode = True
    current_formation = shape
    formation_offsets = []
    mode_label.text = label_text
    mode_label.color = color.yellow
    show_notification(note)
    log_mission_event(f"FORMATION_{shape.upper()}")


def input(key):
    global current_mode, formation_mode, current_formation, formation_offsets
    global obstacle_on, threat_state, heatmap_on, show_nav_ghosts

    if ops.key(key):                 # v3: F1-F9 mission-ops triggers
        if proof_label.enabled:
            proof_label.text = "\n".join(ops.proof_lines())
        return

    # BUGFIX: 'l' (landing) is list se hata diya — pehle landing dabate hi landing wale drones
    # turant reactivate ho jaate the (landing cancel).
    if key == 'p':
        proof_label.enabled = not proof_label.enabled
        if proof_label.enabled:
            proof_label.text = "\n".join(ops.proof_lines())
        return

    if key == 'c':
        ops.request_frame()
        show_notification("C - Camera re-framed on the arena")
        return

    if key in ('m', '1', '2', '3', '4', 'o', 't', 'y') and ops.active:
        ops.stop()                   # manual Mode A/B + formation keys take over (before: they were silently ignored while ops ran)

    if key in ('m', '1', '2', '3', '4', 'o', 't', 'y', 'h', 'j', 'g'):
        reactivated_count = sum(1 for d in drones if d.reactivate())
        if reactivated_count > 0:
            show_notification(f"Reactivating {reactivated_count} drones")

    if key == 'm':
        formation_mode = False
        if current_mode == 'A':
            current_mode = 'B'
            mode_label.text = "MODE B — Individual Brain (Independent)"
            mode_label.color = color.orange
            show_notification("M — Switched to Individual Mode")
        else:
            current_mode = 'A'
            mode_label.text = "MODE A — Collective Brain (Boids)"
            mode_label.color = color.cyan
            show_notification("M — Switched to Collective Mode")
        log_mission_event(f"MODE_SWITCH_{current_mode}")

    if key == '1':
        engage_formation('grid', "FORMATION — Grid (Patrolling)", "1 — Grid Formation Engaged")
    if key == '2':
        engage_formation('circle', "FORMATION — Circle (Patrolling)", "2 — Circle Formation Engaged")
    if key == '3':
        engage_formation('v', "FORMATION — V Shape (Patrolling)", "3 — V-Formation Engaged")
    if key == '4':
        engage_formation('expanding_square', "SEARCH — Expanding Square (Patrolling)", "4 — Expanding Square Formation Engaged")

    if key == 'o':
        obstacle_on = not obstacle_on
        obstacle_entity.enabled = obstacle_on
        status_label.text = f"Obstacle: {'ON' if obstacle_on else 'OFF'} | Threat: {threat_state.upper()}"
        show_notification("O — Obstacle Avoidance " + ("Activated" if obstacle_on else "Deactivated"))
        log_mission_event("OBSTACLE_" + ("ON" if obstacle_on else "OFF"))

    if key == 't':
        threat_state = 'off' if threat_state == 'flee' else 'flee'
        threat_entity.enabled = (threat_state != 'off')
        status_label.text = f"Obstacle: {'ON' if obstacle_on else 'OFF'} | Threat: {threat_state.upper()}"
        show_notification("T — Threat FLEE Mode " + ("Activated" if threat_state == 'flee' else "Deactivated"))
        log_mission_event(f"THREAT_{threat_state.upper()}")

    if key == 'y':
        threat_state = 'off' if threat_state == 'surround' else 'surround'
        threat_entity.enabled = (threat_state != 'off')
        status_label.text = f"Obstacle: {'ON' if obstacle_on else 'OFF'} | Threat: {threat_state.upper()}"
        show_notification("Y — Threat SURROUND Mode " + ("Activated" if threat_state == 'surround' else "Deactivated"))
        log_mission_event(f"THREAT_{threat_state.upper()}")

    if key == 'k' and ops.engine is not None:
        ops.kill_random()            # engine-aware kill (legacy path below destroyed the entity under a live engine -> crash)
    elif key == 'k':
        if len(drones) > 1:
            victim = random.choice(drones)
            victim.dag.add_event('DRONE_LOST')
            nearest = min(
                (d for d in drones if d.id != victim.id),
                key=lambda d: (d.position - victim.position).length()
            )
            sync_dags(victim, nearest)
            network.drop_drone(victim)      # BUGFIX: dead drone ke pending syncs purge
            drones.remove(victim)
            destroy(victim)
            formation_offsets = []
            count_label.text = f"Active Drones: {len(drones)}"
            show_notification("K - Drone Lost: DAG Data Merged to Swarm")

    if key == 'h':
        heatmap_on = not heatmap_on
        if not heatmap_on:
            for row in heatmap_cells:
                for cell in row:
                    cell.color = color.rgba(0, 0, 0, 0)
        show_notification("H — Coverage Heatmap " + ("Enabled" if heatmap_on else "Disabled"))

    if key == 'l':
        for d in drones:
            d.start_landing()
        show_notification("L — Landing Sequence Initiated")
        log_mission_event("LANDING_SEQUENCE")

    if key == 'j':
        if not spectrum.jammer_active:
            spectrum.jammer_active = True
            jammer_zone.enabled = True
            flying_drones = [d for d in drones if d.state == 'flying' and not d.compromised]
            if flying_drones:
                victim = random.choice(flying_drones)
                # forged event: SAHI hash, par signature nahi — baseline hash-check ise nahi pakadta,
                # Ed25519 verification pakadta hai
                inject_forged_event(victim)
                show_notification(f"J — Jammer ON ({spectrum.jammer.mode}) + Forged DAG event on D{victim.id}")
            log_mission_event("JAMMER_DETECTED")
        else:
            spectrum.jammer_active = False
            jammer_zone.enabled = False
            show_notification("J — Jammer OFF")

    if key == 'u':
        jam = spectrum.jammer
        jam.mode = JAMMER_MODES[(JAMMER_MODES.index(jam.mode) + 1) % len(JAMMER_MODES)]
        show_notification(f"U — Jammer type: {jam.mode.upper()}")

    if key == 'e':
        show_nav_ghosts = not show_nav_ghosts
        show_notification("E — Nav-error lines " + ("ON (yellow: true -> believed)" if show_nav_ghosts else "OFF"))

    if key == 'g':
        new_gnss_state = not drones[0].gnss_denied if drones else False
        for d in drones:
            d.gnss_denied = new_gnss_state
        status_label.text = (
            f"Obstacle: {'ON' if obstacle_on else 'OFF'} | Threat: {threat_state.upper()} | "
            f"GNSS-Denied: {'ON' if new_gnss_state else 'OFF'}"
        )
        show_notification("G — GNSS-Denied Navigation " + ("ACTIVATED (drones drifting)" if new_gnss_state else "Deactivated"))
        log_mission_event("GNSS_DENIED_" + ("ON" if new_gnss_state else "OFF"))


app.run()
