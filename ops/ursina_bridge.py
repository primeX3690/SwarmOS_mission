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

    # -- keys ---------------------------------------------------------------------
    def key(self, k):
        if k not in ('f1', 'f2', 'f3', 'f4', 'f5', 'f6', 'f7', 'f8', 'f9'):
            return False
        if k == 'f9':
            if not self.use_cases:
                self.notify("F9 — no plugins in this build")
                return True
            self.uc_index += 1
            s = plugins.get(self.current_plugin(), self.profile)
            self.notify(f"F9 — Use-case: {s.title}  [{s.group}]  (press F1 to launch)")
            return True
        eng = self._ensure()
        if k == 'f1':
            pid = self.current_plugin()
            if pid is None:
                self.notify("F1 — no plugin available in this build")
                return True
            for d in self.drones:
                d.reactivate()
            n = len([d for d in self.drones if d.state != 'destroyed'])
            spec = plugins.get(pid, self.profile)
            if spec.configure:
                spec.configure(eng)
            half = config.GROUND_SIZE * 0.4 if hasattr(config, 'GROUND_SIZE') else 16
            if spec.mission.__module__.endswith(('linear_patrol', 'perimeter')):
                mission = spec.mission(n_drones=n, polyline=((-half, -half), (half, -half), (half, half), (-half, half), (-half, -half)) if spec.id.endswith('perimeter') else ((-half, -half * 0.5), (0, half * 0.5), (half, -half * 0.5)))
            else:
                mission = spec.mission(rect=(-half, -half, half, half), n_drones=n, swath=eng.cfg.swath)
            self._mission, self._anom_i = mission, 0
            eng.mission_done_logged = False
            self.active = True
            ok = eng.upload_mission(dict(mission))
            self.notify(f"F1 — Mission uploaded: {spec.title}" if ok else "F1 — upload FAILED: ground link jammed")
            self.log_event(f"OPS_MISSION_{pid}")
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
                self.notify("F4 — need >= 3 flying drones")
                return True
            v = random.choice(fl)
            if not self._kill_toggle:
                eng.kill(v.id)
                if self.on_kill:
                    self.on_kill(v)
                self.notify(f"F4 — Drone D{v.id} KILLED: peers detect < 1 s, task re-auctioned")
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
