"""docs/ENDURANCE.md from endurance.py — python tools/gen_endurance_report.py"""
import os, sys
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, ROOT)
import endurance as E

out = ["# Endurance / range / payload / speed capability (generated)", "",
       "First-principles model (endurance.py). Class-typical airframes — replace with your datasheet via `Airframe(...)`.",
       "Times are mission-usable (80% depth of discharge, 20% reserve).", "",
       "| Airframe | Payload | Hover (min) | Max endurance (min @ m/s) | Max range (km @ m/s) | Hover power (W) | Lift OK |", "|---|---|---|---|---|---|---|"]
for k, f in E.CATALOG.items():
    for frac in (0.0, 0.5, 1.0):
        r = E.performance(f, f.payload_max * frac)
        hv = f"{r['hover_min']:.1f}" if r['hover_min'] else '—'
        out.append(f"| {k} | {r['payload_kg']:.2f} kg | {hv} | {r['max_endurance_min']:.1f} @ {r['v_best_endurance']:.1f} | {r['max_range_km']:.1f} @ {r['v_best_range']:.1f} | {r['power_hover_w']:.0f} | {'yes' if r['lift_ok'] else 'NO'} |")
out += ["", "## Environment (50% payload)", "", "| Airframe | Condition | Endurance (min) | Round-trip radius (km) | Lift OK |", "|---|---|---|---|---|"]
for k in ('small_quad', 'medium_hex', 'vtol_wing'):
    f = E.CATALOG[k]
    for name, kw in (('sea level 25°C calm', {}), ('3000 m, +15°C offset', dict(alt_m=3000, delta_t_c=15)), ('cold −10°C', dict(ambient_c=-10)), ('8 m/s wind', dict(wind_ms=8))):
        r = E.performance(f, f.payload_max * 0.5, **kw)
        out.append(f"| {k} | {name} | {r['max_endurance_min']:.1f} | {r['round_trip_radius_km']:.1f} | {'yes' if r['lift_ok'] else 'NO'} |")
s = E.plan_sorties(E.CATALOG['vtol_wing'], track_km=100, speed_ms=20, wind_ms=4)
c = E.swarm_capability(E.CATALOG['small_quad'], 10, area_km2=1.0, swath_m=30, speed_ms=8, deadline_min=240)
out += ["", "## Mission feasibility examples", "",
        f"- **100 km railway line, 1 VTOL-wing, 20 m/s, 4 m/s wind:** {s['sorties']} sorties, {s['km_per_sortie']:.0f} km/sortie, {s['total_flight_h']:.1f} h flight + {s['turnaround_min']:.0f} min turnaround each. With N drones the line is split by arc-length (ops/tasks.py).",
        f"- **1 km² field, 10 small quads, 30 m swath, 8 m/s:** {c['track_km']:.0f} km total track, {c['per_drone_km']:.1f} km/drone → {c['sorties']} sortie(s), wall time {c['wall_min']:.0f} min (deadline 240 min: {'MET' if c['meets_deadline'] else 'NOT met'}).",
        "", "Speed capability = `v_max` per airframe; best-endurance and best-range speeds are derived from the power curve, not assumed.",
        "", "**Model limits (honest):** VTOL transition/hover energy and extra battery mass are NOT modelled (derate the fixed-wing/VTOL numbers 15-25%); nano result sits at the v_max boundary; wind uses constant speed (no gusts/turn losses); battery = simple DoD/C-rate/temperature factors, not a cell model."]
open(os.path.join(ROOT, 'docs', 'ENDURANCE.md'), 'w', encoding='utf-8').write("\n".join(out) + "\n")
print('docs/ENDURANCE.md written')
