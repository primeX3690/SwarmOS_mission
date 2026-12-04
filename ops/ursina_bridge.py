"""
ops/ursina_bridge.py — live Ursina demo triggers + HUD
===================================================================================
main.py yahan se OpsOverlay use karta hai. Legacy F-keys remain unchanged; new simulation controls use unused letters:

  F1  Mission upload      : area/corridor mission (profile ke plugin se) -> drones khud area split karke nikal padte hain
  F2  GPS + Ground link CUT (toggle)  : Ground Link: JAMMED, GPS: OFF -> swarm VIO+UWB se mission chalata rehta hai
  F3  Threat spawn        : 2 best-scored drones standoff ring pe track/contain (non-kinetic); baaki surveillance
  F4  Drone Kill / Hack   : pehli dabaan = kill (self-heal <1 s), doosri = captured-key hack (quorum revoke), phir alternate
  F5  Auto RTH            : sab base wapas + data sync (mission khatam hone par ye khud hota hai)
  F6  Battery stress      : 2 drones ki battery low -> relief rotation
  F7  Mode switch         : AUTO -> OFFLINE (P2P mesh only) -> ONLINE (gateway) cycle
  F8  Anomaly spawn       : nakli anomaly; drone guzre to ANOMALY DETECTED | Photo Captured | Location sent
  F9  Use-case cycle      : profile ke available plugins (civilian: agri/rail/perimeter/SAR/mining; defence: recon/overwatch/track)
  I/Q/V/S/R/D/B           : mesh mode, GPS test, ground-link test, reserve join, staggered RTH, vehicle-profile selection, battery rotation
HUD (left-bottom): Profile/Alt, Ground vs Mesh link, GPS/Nav source, Online/Offline, Tasks, DAG ledger consensus, alerts.
"""
import random

from ursina import Vec3
try:
    from ursina import Entity, Mesh, color
except ImportError:            # headless test stub: no visuals
    Entity = Mesh = color = None

import config
from ops import keymap
import plugins
import profiles
from ops import sector_demo
from nav_modes import install
from ops.engine import OpsEngine, OpsConfig
from ops.landing_queue import LandingQueue
from core.vehicle_profiles import set_vehicle_profile
from core.mesh_tdma import MeshTDMAScheduler
from core.ekf_fusion import EKF3
from core.autonomy_manager import AutonomyManager
from ops.sector_algorithms import action_labels, execute_action


class OpsOverlay:
    def __init__(self, drones, notify, log_event, hud_label=None, threat_visual=None, spawn_marker=None,
                 on_kill=None, key_legend_label=None):
        keymap.validate_keymap()
        self.drones = drones
        self.notify, self.log_event = notify, log_event
        self.hud_label, self.threat_visual, self.spawn_marker, self.on_kill = hud_label, threat_visual, spawn_marker, on_kill
        self.key_legend_label = key_legend_label
        self.engine = None
        self.active = False
        self.profile = profiles.build_mode()
        self._plugin_specs = plugins.discover(self.profile)
        self.use_cases = sorted(self._plugin_specs)
        self.uc_index = 0
        self._kill_toggle = False
        self._threat_n = 0
        self._mission = None          # active mission dict (geometry for F8)
        self._anom_i = 0              # F8 press counter -> cycles the sector's anomaly kinds
        self._modes = ['AUTO', 'OFFLINE', 'ONLINE']
        self.frame_request = None     # (cx, cz, height) -> main.py smoothly moves the camera there
        self._zone = None             # F9 preview outline entity (use-case footprint on the ground)
        self._rth_queue = []
        self._rth_slot_timer = 0.0
        self._takeoff_queue = []
        self._sim_time = 0.0
        self.landing_queue = LandingQueue(spacing_s=0.75)
        self.takeoff_scheduler = LandingQueue(spacing_s=0.75)
        self.mesh_scheduler = MeshTDMAScheduler(max_nodes=max(1, len(drones)))
        self.mesh_tdma_enabled = False
        self._scheduled_mesh_packets = ()
        self._last_sector_result = None
        self.ekf_estimators = {}
        self.autonomy_managers = {}
        self._fusion_velocity = {}
        self._vehicle_profiles = ('QUADCOPTER', 'FIXED_WING', 'JET')
        self._vehicle_profile_index = 0
        self._refresh_key_legend()

    # -- helpers -----------------------------------------------------------------
    def _ensure(self):
        if self.engine is None:
            for d in self.drones:
                if getattr(d, 'nav', None) is None or d.nav.guard is None:
                    install(d)
            self.engine = OpsEngine(self.drones, cfg=OpsConfig.ursina_scale(), profile=self.profile,
                                    pct_per_s=lambda d: config.BATTERY_DRAIN_RATE)
            for drone in self.drones:
                node_id = str(drone.id)
                self.ekf_estimators[node_id] = EKF3((drone.position.x, drone.position.y, drone.position.z))
                self.autonomy_managers[node_id] = AutonomyManager(
                    max_distance_m=max(1.0, self.engine.cfg.ground_range),
                    min_rssi_dbm=-85.0,
                    recovery_distance_m=max(0.5, self.engine.cfg.ground_range * 0.8),
                )
                self._fusion_velocity[node_id] = (drone.velocity.x, drone.velocity.y, drone.velocity.z)
        return self.engine

    def current_plugin(self):
        return self.use_cases[self.uc_index % len(self.use_cases)] if self.use_cases else None

    def _current_spec(self):
        pid = self.current_plugin()
        return self._plugin_specs.get(pid) if pid else None

    def _refresh_key_legend(self):
        if self.key_legend_label is None:
            return
        spec = self._current_spec()
        labels = action_labels(spec.group, spec.sector, spec.id) if spec else ('No sector', 'No sector', 'No sector')
        self.key_legend_label.text = "\n".join(
            keymap.legend_lines() +
            (f"Action A: {labels[0]}  N: {labels[1]}  W: {labels[2]}",)
        )

    def _cycle_sector(self, step):
        if not self.use_cases:
            self.notify("Sector cycle - no plugins available in this build")
            return True
        self.uc_index = (self.uc_index + step) % len(self.use_cases)
        spec = self._current_spec()
        self._show_zone(spec)
        self.request_frame()
        self._refresh_key_legend()
        self.notify(f"Sector: {spec.sector} [{spec.group}] — {spec.title}")
        return True

    def _run_sector_action(self, action_number):
        spec = self._current_spec()
        if spec is None:
            self.notify("Sector action - no active sector")
            return True
        half = self._half()
        bounds = (-half, -half, half, half)
        self._last_sector_result = execute_action(
            spec.group, spec.sector, action_number, self.drones, bounds, spec.id,
        )
        count = len(self._last_sector_result) if hasattr(self._last_sector_result, '__len__') else 1
        labels = action_labels(spec.group, spec.sector, spec.id)
        self.notify(f"{keymap.CONTEXT_BINDINGS[action_number + 1][0].upper()} - {labels[action_number - 1]}: {count} result(s)")
        return True

    def _join_mesh_node(self, node_id):
        challenge = self.mesh_scheduler.begin_join(node_id)
        if challenge.get('state') == 'joined':
            return True
        proof = self.mesh_scheduler.make_join_proof(challenge)
        return self.mesh_scheduler.complete_join(node_id, proof)

    def _schedule_mesh_state(self):
        if not self.mesh_tdma_enabled:
            self._scheduled_mesh_packets = ()
            return
        live_ids = {str(d.id) for d in self.drones if d.state != 'destroyed'}
        for node_id in tuple(self.mesh_scheduler.members):
            if node_id not in live_ids:
                self.mesh_scheduler.leave(node_id, self.mesh_scheduler.leave_token(node_id))
        now_ms = int(self._sim_time * 1000)
        scheduled = []
        for drone in self.drones:
            if drone.state in ('takeoff', 'flying', 'rth', 'landing'):
                self._join_mesh_node(drone.id)
            if str(drone.id) not in self.mesh_scheduler.members:
                continue
            pose = getattr(drone, 'estimated_position', drone.position)
            payloads = {
                'VIO': (float(pose.x), float(pose.y), float(pose.z)),
                'BATTERY': float(drone.battery),
                'DAG': int(drone.dag.size()),
            }
            scheduled.extend(
                self.mesh_scheduler.packet_slot(
                    drone.id, kind, payload, now_ms, interval_ms=self._last_dt * 1000.0,
                )
                for kind, payload in payloads.items()
            )
            agent = self.engine.agents[str(drone.id)]
            for packet in scheduled[-len(payloads):]:
                if packet['transmit_now']:
                    agent.send(packet['kind'], packet['payload'], ttl=1)
        self._scheduled_mesh_packets = tuple(scheduled)

    def _update_fusion_and_autonomy(self, dt):
        if dt <= 0.0:
            return
        for drone in self.drones:
            node_id = str(drone.id)
            estimator = self.ekf_estimators[node_id]
            velocity = (float(drone.velocity.x), float(drone.velocity.y), float(drone.velocity.z))
            previous = self._fusion_velocity[node_id]
            accel = getattr(
                drone, 'acceleration',
                tuple((velocity[i] - previous[i]) / dt for i in range(3)),
            )
            estimator.predict(accel, dt, wind_sigma=float(getattr(drone, 'wind_sigma', 0.0)),
                              low_light=bool(getattr(drone, 'low_light', False)),
                              gyro=getattr(drone, 'angular_rates', (0.0, 0.0, 0.0)))
            measured_attitude = getattr(drone, 'attitude', None)
            if measured_attitude is not None:
                estimator.update_attitude(measured_attitude)
            flow = getattr(drone, 'optical_flow_velocity', (velocity[0], velocity[2]))
            estimator.update_optical_flow(
                float(flow[0]), float(flow[1]), quality=float(getattr(drone, 'vio_quality', 1.0)),
                low_light=bool(getattr(drone, 'low_light', False)),
            )
            lidar = getattr(drone, 'lidar_altitude', drone.position.y)
            barometer = getattr(drone, 'barometer_altitude', drone.position.y)
            estimator.update_lidar_altitude(float(lidar))
            estimator.update_barometer(float(barometer))
            gps_ok = not self.engine.cut_gps_all and not getattr(drone, 'gnss_denied', False)
            gps = getattr(drone, 'gps_position', (drone.position.x, drone.position.y, drone.position.z))
            estimator.update_gps(gps, available=gps_ok)
            drone.fused_position = estimator.position
            drone.fused_velocity = estimator.velocity
            drone.fused_attitude = estimator.attitude
            drone.fused_angular_rates = estimator.angular_rates
            self._fusion_velocity[node_id] = velocity

            manager = self.autonomy_managers[node_id]
            base_x, base_z = self.engine.cfg.base
            distance = ((drone.position.x - base_x) ** 2 +
                        (drone.position.z - base_z) ** 2) ** 0.5
            rssi_percent = float(getattr(drone, 'signal_strength', 100.0))
            rssi = -100.0 + 0.6 * max(0.0, min(100.0, rssi_percent))
            if not self.engine.ground_link_up:
                rssi = -120.0
            drone.autonomy_mode = manager.update(distance, rssi, dt)

    def _half(self):
        return config.GROUND_SIZE * 0.4 if hasattr(config, 'GROUND_SIZE') else 16

    def _geometry(self, spec):
        """(x, z) outline of this use-case's mission area/corridor (same geometry F1 uploads)."""
        half = self._half()
        mod = getattr(spec.mission, '__module__', '')
        if mod.endswith(('linear_patrol', 'perimeter')):
            if spec.id.endswith('perimeter'):
                return [(-half, -half), (half, -half), (half, half), (-half, half), (-half, -half)]
            return [(-half, -half * 0.5), (0, half * 0.5), (half, -half * 0.5)]
        return [(-half, -half), (half, -half), (half, half), (-half, half), (-half, -half)]

    def _show_zone(self, spec):
        """Draw the selected use-case footprint on the ground (so F9 visibly changes something)."""
        if Entity is None:
            return
        pts = self._geometry(spec)
        verts = [Vec3(x, 0.15, z) for x, z in pts]
        if self._zone is None:
            self._zone = Entity(color=color.rgba(1, 0.85, 0.1, 0.9))
        self._zone.model = Mesh(vertices=verts, mode='line', thickness=4)
        self._zone.enabled = True

    def proof_lines(self):
        """14-point proof for the CURRENT use-case/sector (measured by tools/sector_matrix.py, cached in reports/sector_matrix.json)."""
        import json
        import os
        pid = self.current_plugin()
        path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'reports', 'sector_matrix.json')
        if pid is None:
            return ["14-POINT PROOF - no plugin in this build"]
        if not os.path.exists(path):
            return ["14-POINT PROOF - run:  python tools/sector_matrix.py   (creates reports/sector_matrix.json)"]
        try:
            data = json.load(open(path, encoding='utf-8'))
            row = next(r for r in data['rows'] if r['plugin'] == pid)
        except Exception:
            return [f"14-POINT PROOF - no cached row for {pid}: python tools/sector_matrix.py --plugin {pid}"]
        names = dict(data['points'])
        out = [f"14-POINT PROOF  |  {row['group'].upper()} / {row['title']}  (P = close)"]
        for n in range(1, 15):
            v = row['verdict'].get(str(n))
            tag = 'n/a ' if v is None or (n == 13 and not v) else ('PASS' if v else 'FAIL')
            out.append(f"{n:>2}. [{tag}] " + str(names.get(n, names.get(str(n), ''))).replace('<', 'under ').replace('>', ''))
        if self.engine is not None:
            done, tot = self.engine.tasks_progress()
            out.append(f"live now: tasks {done}/{tot}, mode {self.engine.online_mode}, GPS {'OFF' if self.engine.cut_gps_all else 'ON'}")
        return out

    def request_frame(self):
        """Ask main.py to frame the whole arena (mission area + altitude) in the camera."""
        h = self._half()
        self.frame_request = (0.0, h * 0.15, h * 2.9)

    def stop(self):
        """Hand control back to manual Mode A/B + formation keys (M, 1-4 ...). F1 resumes ops."""
        if self.active:
            self.active = False
            self.notify("Mission ops paused - manual mode (F1 = resume mission)")

    def kill_random(self):
        """K key when ops engine exists: kill through the engine so agents/auctions stay consistent."""
        eng = self._ensure()
        fl = [d for d in self.drones if d.state == 'flying' and not d.compromised]
        if len(fl) < 2:
            return False
        v = random.choice(fl)
        eng.kill(v.id)
        if self.on_kill:
            self.on_kill(v)
        self.notify(f"K - Drone D{v.id} lost: peers re-auction its task, DAG data merged")
        return True

    def _launch(self, eng):
        pid = self.current_plugin()
        if pid is None:
            self.notify("F1 - no plugin available in this build")
            return False
        self._takeoff_queue = []
        self.takeoff_scheduler = LandingQueue(spacing_s=0.75)
        for d in self.drones:
            if d.state in ('landed', 'landing'):
                self._takeoff_queue.append(d)
                self.takeoff_scheduler.enqueue(d.id, operation='takeoff')
            else:
                d.reactivate()
        n = len([d for d in self.drones if d.state != 'destroyed'])
        spec = plugins.get(pid, self.profile)
        if spec.configure:
            spec.configure(eng)
        half = self._half()
        if spec.mission.__module__.endswith(('linear_patrol', 'perimeter')):
            mission = spec.mission(n_drones=n, polyline=tuple(self._geometry(spec)))
        else:
            mission = spec.mission(rect=(-half, -half, half, half), n_drones=n, swath=eng.cfg.swath)
        self._mission, self._anom_i = mission, 0
        eng.mission_done_logged = False
        self.active = True
        self._show_zone(spec)
        self.request_frame()
        ok = eng.upload_mission(dict(mission))
        self.notify(f"F1 - Mission uploaded: {spec.title}" if ok else
                    "F1 - Ground link JAMMED: upload refused (press F2 to restore link, then F1)")
        self.log_event(f"OPS_MISSION_{pid}")
        return True

    # -- keys ---------------------------------------------------------------------
    def key(self, k):
        if k in keymap.CONTEXT_BINDINGS_KEYS:
            if k == 'x':
                return self._cycle_sector(-1)
            if k == 'z':
                return self._cycle_sector(1)
            return self._run_sector_action({'a': 1, 'n': 2, 'w': 3}[k])
        if k in keymap.NEW_BINDINGS_KEYS:
            return self._new_key(k)
        if k not in ('f1', 'f2', 'f3', 'f4', 'f5', 'f6', 'f7', 'f8', 'f9'):
            return False
        if k == 'f9':
            if not self.use_cases:
                self.notify("F9 - no plugins in this build")
                return True
            self.uc_index = (self.uc_index + 1) % len(self.use_cases)
            s = self._current_spec()
            self._show_zone(s)
            self.request_frame()
            self._refresh_key_legend()
            self.notify(f"F9 - Use-case {self.uc_index % len(self.use_cases) + 1}/{len(self.use_cases)}: {s.title}  [{s.group}/{s.sector}]  - F1 = launch")
            return True
        eng = self._ensure()
        if k not in ('f1', 'f5') and not self.active:
            if not self._launch(eng):
                return True
            self.notify(f"Auto-started mission ({self.current_plugin()}) so {k.upper()} has something to act on")
        if k == 'f1':
            self._launch(eng)
        elif k == 'f2':
            cut = eng.ground_link_up or not eng.cut_gps_all
            eng.cut_ground_link(cut); eng.cut_gps(cut); eng.uplink_up = not cut
            self.notify("F2 — GPS + Ground Link CUT: swarm continues on VIO + UWB mesh" if cut else "F2 — GPS + Ground Link RESTORED")
            self.log_event("OPS_LINK_GPS_" + ("CUT" if cut else "RESTORED"))
        elif k == 'f3':
            self._threat_n += 1
            tid = f"T{self._threat_n}"
            p = (random.uniform(-8, 8), random.uniform(-8, 8))
            eng.spawn_threat(p, vel=(random.uniform(-0.2, 0.2), random.uniform(-0.2, 0.2)), tid=tid)
            if self.threat_visual:
                self.threat_visual(p)
            self.notify(f"F3 — Threat {tid} spawned: bidding -> 2 shadow drones (standoff {eng.cfg.standoff:.0f} m)")
            self.log_event(f"OPS_THREAT_{tid}")
        elif k == 'f4':
            fl = [d for d in self.drones if d.state == 'flying' and not d.compromised]
            if len(fl) < 3:
                self.notify("F4 - need at least 3 flying drones")
                return True
            v = random.choice(fl)
            if not self._kill_toggle:
                eng.kill(v.id)
                if self.on_kill:
                    self.on_kill(v)
                self.notify(f"F4 — Drone D{v.id} KILLED: peers detect in under 1 s, task re-auctioned")
            else:
                eng.hack(v.id, offset=(15.0, 0.0))
                self.notify(f"F4 — Drone D{v.id} HACKED (valid key, lying): reputation -> quorum -> key revocation")
            self._kill_toggle = not self._kill_toggle
        elif k == 'f5':
            for d in self.drones:
                d.start_rth()
            self.notify("F5 — RTH: returning to base, data sync on landing")
        elif k == 'f6':
            fl = [d for d in self.drones if d.state == 'flying' and any(t for t in eng.agents[str(d.id)].my)]
            for d in random.sample(fl, min(2, len(fl))):
                d.battery = min(d.battery, config.OPS_SWAP_BATTERY - 1)
            self.notify("F6 — Battery stress on 2 drones: release task -> RTH, relief claims it")
        elif k == 'f7':
            eng.online_mode = self._modes[(self._modes.index(eng.online_mode) + 1) % 3]
            self.notify(f"F7 — Mode: {eng.online_mode} ({'P2P mesh only' if eng.online_mode == 'OFFLINE' else 'gateway uplink'})")
        elif k == 'f8':
            pid = self.current_plugin()
            spec = plugins.get(pid, self.profile) if pid else None
            kind = sector_demo.pick_kind(spec, self._anom_i)
            self._anom_i += 1
            p = sector_demo.anomaly_spot(self._mission, extent=14.0)
            eng.spawn_anomaly(p, kind=kind)
            if self.spawn_marker:
                try:
                    self.spawn_marker(p, kind)
                except TypeError:
                    self.spawn_marker(p)
            self.notify(f"F8 — {kind.upper()} planted" + (f" [{spec.sector}]" if spec else "") + ": fly-over -> alert + photo + location")
        return True

    def _new_key(self, k):
        eng = self._ensure()
        if not self.active and not self._launch(eng):
            return True
        if k == 'i':
            eng.online_mode = 'OFFLINE' if eng.online_mode != 'OFFLINE' else 'AUTO'
            eng.uplink_up = True
            self.mesh_tdma_enabled = eng.online_mode == 'OFFLINE'
            mode = 'P2P mesh only' if eng.online_mode == 'OFFLINE' else 'gateway when available'
            self.notify(f"I - {eng.online_mode}: {mode}; TDMA {'ON' if self.mesh_tdma_enabled else 'OFF'}")
        elif k == 'q':
            cut = not eng.cut_gps_all
            eng.cut_gps(cut)
            self.notify("Q - GPS dropout enabled; VIO + UWB navigation" if cut else "Q - GPS restored")
        elif k == 'v':
            cut = eng.ground_link_up
            eng.cut_ground_link(cut)
            eng.uplink_up = not cut
            self.notify("V - Ground link cut; onboard autonomy and local mesh remain active" if cut
                        else "V - Ground link restored")
        elif k == 's':
            reserves = [d for d in self.drones if d.state in ('grounded', 'landed')]
            if not reserves:
                self.notify("S - No grounded or landed reserve node is available to join")
                return True
            reserve = min(reserves, key=lambda d: (d.battery < eng.cfg.reserve_min_pct, d.id))
            if not self._join_mesh_node(reserve.id):
                self.notify(f"S - D{reserve.id} rejected by authenticated mesh join")
                return True
            self.mesh_tdma_enabled = True
            joined = reserve.reactivate() if reserve.state == 'landed' else True
            if reserve.state == 'grounded':
                reserve.takeoff_delay = 0.0
            if joined:
                self.notify(f"S - Reserve D{reserve.id} joining; authenticated mesh messaging is enabled")
            else:
                self.notify(f"S - D{reserve.id} cannot join: battery below safe launch threshold")
        elif k == 'r':
            self._rth_queue = [d for d in self.drones if d.state == 'flying']
            self._rth_queue.sort(key=lambda d: d.id)
            self.landing_queue = LandingQueue(spacing_s=0.75)
            for drone in self._rth_queue:
                self.landing_queue.enqueue(drone.id, operation='landing')
            self._rth_slot_timer = 0.0
            self._service_rth_queue(0.0)
            total = len(self._rth_queue) + sum(d.state == 'rth' for d in self.drones)
            self.notify(f"R - Staggered RTH queued for {total} aircraft")
        elif k == 'd':
            self._vehicle_profile_index = (self._vehicle_profile_index + 1) % len(self._vehicle_profiles)
            profile = self._vehicle_profiles[self._vehicle_profile_index]
            for drone in self.drones:
                set_vehicle_profile(drone, profile)
            self.notify(f"D - Fleet vehicle profile set to {profile}")
        elif k == 'b':
            candidates = [d for d in self.drones if d.state == 'flying' and
                          self.engine.agents[str(d.id)].my]
            if not candidates:
                self.notify("B - No flying task-carrying node is available for battery rotation")
                return True
            victim = min(candidates, key=lambda d: d.battery)
            victim.battery = min(victim.battery, eng.cfg.swap_pct - 1.0)
            self.notify(f"B - D{victim.id} battery stress; task release and reserve relay enabled")
        return True

    def _service_rth_queue(self, dt):
        self._sim_time += max(0.0, dt)
        while self._takeoff_queue:
            node_id = self.takeoff_scheduler.next_due(self._sim_time, operation='takeoff')
            if node_id is None:
                break
            drone = self._takeoff_queue.pop(0)
            if str(drone.id) != node_id:
                raise RuntimeError('takeoff queue order diverged from launch queue')
            if not drone.reactivate():
                self.notify(f"Takeoff queue - D{drone.id} could not reactivate")
        if self._rth_queue:
            node_id = self.landing_queue.next_due(self._sim_time, operation='landing')
            if node_id is not None:
                drone = self._rth_queue.pop(0)
                if str(drone.id) != node_id:
                    raise RuntimeError('landing queue order diverged from RTH queue')
                drone.start_rth()
                self._rth_slot_timer = self.landing_queue.spacing_s
            else:
                self._rth_slot_timer = max(0.0, self._rth_slot_timer - dt)

    # -- per frame ----------------------------------------------------------------
    def pre(self, dt):
        """Decisions + messaging. Caller then moves drones."""
        self._last_dt = max(0.0, dt)
        self._service_rth_queue(dt)
        self.engine.step(dt)
        self._update_fusion_and_autonomy(dt)
        self._schedule_mesh_state()

    def post(self, dt):
        self.engine.post(dt)
        if self.hud_label is not None:
            active = sum(d.autonomy_mode == AutonomyManager.LINK_ACTIVE for d in self.drones)
            edge = len(self.drones) - active
            lines = self.engine.hud(profile_label=profiles.label(self.profile))
            lines.append(f"Autonomy: LINK_ACTIVE {active} | EDGE_AUTONOMOUS {edge}")
            self.hud_label.text = "\n".join(lines)
        self._refresh_key_legend()
        if self.engine.threats and self.threat_visual:
            th = next(iter(self.engine.threats.values()))
            self.threat_visual(tuple(th['pos']))
        elif not self.engine.threats and self.threat_visual:
            self.threat_visual(None)
