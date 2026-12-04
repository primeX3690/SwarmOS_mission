"""
ops/ursina_bridge.py — live Ursina demo of the 5 core triggers + HUD (brief point J)
===================================================================================
main.py yahan se OpsOverlay use karta hai. Keys (sab F-keys, purani keys untouched):

  F1  Mission upload      : area/corridor mission (profile ke plugin se) -> drones khud area split karke nikal padte hain
  F2  GPS + Ground link CUT (toggle)  : Ground Link: JAMMED, GPS: OFF -> swarm VIO+UWB se mission chalata rehta hai
  F3  Threat spawn        : 2 best-scored drones standoff ring pe track/contain (non-kinetic); baaki surveillance
  F4  Drone Kill / Hack   : pehli dabaan = kill (self-heal <1 s), doosri = captured-key hack (quorum revoke), phir alternate
  F5  Auto RTH            : sab base wapas + data sync (mission khatam hone par ye khud hota hai)
  F6  Battery stress      : 2 drones ki battery low -> relief rotation
  F7  Mode switch         : AUTO -> OFFLINE (P2P mesh only) -> ONLINE (gateway) cycle
  F8  Anomaly spawn       : nakli anomaly; drone guzre to ANOMALY DETECTED | Photo Captured | Location sent
  F9  Use-case cycle      : profile ke available plugins (civilian: agri/rail/perimeter/SAR/mining; defence: recon/overwatch/track)
HUD (left-bottom): Profile/Alt, Ground vs Mesh link, GPS/Nav source, Online/Offline, Tasks, DAG ledger consensus, alerts.
"""
import random

from ursina import Vec3
try:
    from ursina import Entity, Mesh, color
except ImportError:            # headless test stub: no visuals
    Entity = Mesh = color = None

import config
import plugins
import profiles
from ops import sector_demo
from nav_modes import install
from ops.engine import OpsEngine, OpsConfig


class OpsOverlay:
    def __init__(self, drones, notify, log_event, hud_label=None, threat_visual=None, spawn_marker=None, on_kill=None):
        self.drones = drones
        self.notify, self.log_event = notify, log_event
        self.hud_label, self.threat_visual, self.spawn_marker, self.on_kill = hud_label, threat_visual, spawn_marker, on_kill
        self.engine = None
        self.active = False
        self.profile = profiles.build_mode()
        self.use_cases = sorted(plugins.discover(self.profile))
        self.uc_index = 0
        self._kill_toggle = False
        self._threat_n = 0
        self._mission = None          # active mission dict (geometry for F8)
        self._anom_i = 0              # F8 press counter -> cycles the sector's anomaly kinds
        self._modes = ['AUTO', 'OFFLINE', 'ONLINE']
        self.frame_request = None     # (cx, cz, height) -> main.py smoothly moves the camera there
        self._zone = None             # F9 preview outline entity (use-case footprint on the ground)

    # -- helpers -----------------------------------------------------------------
    def _ensure(self):
        if self.engine is None:
            for d in self.drones:
                if getattr(d, 'nav', None) is None or d.nav.guard is None:
                    install(d)
            self.engine = OpsEngine(self.drones, cfg=OpsConfig.ursina_scale(), profile=self.profile,
                                    pct_per_s=lambda d: config.BATTERY_DRAIN_RATE)
        return self.engine

    def current_plugin(self):
        return self.use_cases[self.uc_index % len(self.use_cases)] if self.use_cases else None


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
        for d in self.drones:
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
        if k not in ('f1', 'f2', 'f3', 'f4', 'f5', 'f6', 'f7', 'f8', 'f9'):
            return False
        if k == 'f9':
            if not self.use_cases:
                self.notify("F9 - no plugins in this build")
                return True
            self.uc_index += 1
            s = plugins.get(self.current_plugin(), self.profile)
            self._show_zone(s)
            self.request_frame()
            self.notify(f"F9 - Use-case {self.uc_index % len(self.use_cases) + 1}/{len(self.use_cases)}: {s.title}  [{s.group}/{s.sector}]  - F1 = launch")
            return True
        eng = self._ensure()
        if k not in ('f1', 'f5') and not self.active:
            # F2-F8 before any mission: auto-launch the selected use-case first, otherwise the engine never ticks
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
            kind = sector_demo.pick_kind(spec, self._anom_i)          # sector ka apna anomaly type (round-robin)
            self._anom_i += 1
            p = sector_demo.anomaly_spot(self._mission, extent=14.0)  # mission ki corridor/area par
            eng.spawn_anomaly(p, kind=kind)
            if self.spawn_marker:
                try:
                    self.spawn_marker(p, kind)
                except TypeError:                                     # purana 1-arg marker callback
                    self.spawn_marker(p)
            self.notify(f"F8 — {kind.upper()} planted" + (f" [{spec.sector}]" if spec else "") + ": fly-over -> alert + photo + location")
        return True

    # -- per frame ----------------------------------------------------------------
    def pre(self, dt):
        """Decisions + messaging. Caller then moves drones."""
        self.engine.step(dt)

    def post(self, dt):
        self.engine.post(dt)
        if self.hud_label is not None:
            self.hud_label.text = "\n".join(self.engine.hud(profile_label=profiles.label(self.profile)))
        if self.engine.threats and self.threat_visual:
            th = next(iter(self.engine.threats.values()))
            self.threat_visual(tuple(th['pos']))
        elif not self.engine.threats and self.threat_visual:
            self.threat_visual(None)
