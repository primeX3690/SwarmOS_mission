# Endurance / range / payload / speed capability (generated)

First-principles model (endurance.py). Class-typical airframes — replace with your datasheet via `Airframe(...)`.
Times are mission-usable (80% depth of discharge, 20% reserve).

| Airframe | Payload | Hover (min) | Max endurance (min @ m/s) | Max range (km @ m/s) | Hover power (W) | Lift OK |
|---|---|---|---|---|---|---|
| nano | 0.00 kg | 5.3 | 6.5 @ 12.0 | 4.7 @ 12.0 | 67 | yes |
| nano | 0.03 kg | 4.4 | 5.4 @ 12.0 | 3.9 @ 12.0 | 77 | yes |
| nano | 0.05 kg | 3.7 | 4.6 @ 12.0 | 3.3 @ 12.0 | 88 | yes |
| small_quad | 0.00 kg | 12.4 | 17.6 @ 11.8 | 15.6 @ 17.6 | 216 | yes |
| small_quad | 0.40 kg | 8.5 | 12.3 @ 13.2 | 12.0 @ 18.0 | 298 | yes |
| small_quad | 0.80 kg | 6.2 | 9.1 @ 14.4 | 9.3 @ 18.0 | 389 | yes |
| medium_hex | 0.00 kg | 14.9 | 22.1 @ 12.6 | 20.9 @ 18.8 | 701 | yes |
| medium_hex | 1.50 kg | 10.3 | 15.5 @ 14.0 | 16.2 @ 20.0 | 972 | yes |
| medium_hex | 3.00 kg | 7.5 | 11.5 @ 15.2 | 12.7 @ 20.0 | 1271 | yes |
| heavy_lift | 0.00 kg | 28.8 | 40.0 @ 14.7 | 41.6 @ 18.0 | 7585 | yes |
| heavy_lift | 25.00 kg | 15.8 | 22.0 @ 17.6 | 23.8 @ 18.0 | 13261 | yes |
| heavy_lift | 50.00 kg | 10.0 | 14.0 @ 18.0 | 15.1 @ 18.0 | 19910 | yes |
| vtol_wing | 0.00 kg | — | 150.1 @ 10.9 | 99.9 @ 12.1 | 56 | yes |
| vtol_wing | 0.50 kg | — | 130.1 @ 11.5 | 91.6 @ 12.7 | 64 | yes |
| vtol_wing | 1.00 kg | — | 114.1 @ 12.2 | 84.4 @ 13.3 | 73 | yes |

## Environment (50% payload)

| Airframe | Condition | Endurance (min) | Round-trip radius (km) | Lift OK |
|---|---|---|---|---|
| small_quad | sea level 25°C calm | 12.3 | 6.0 | yes |
| small_quad | 3000 m, +15°C offset | 10.1 | 5.3 | yes |
| small_quad | cold −10°C | 8.6 | 4.2 | yes |
| small_quad | 8 m/s wind | 12.3 | 4.8 | yes |
| medium_hex | sea level 25°C calm | 15.5 | 8.1 | yes |
| medium_hex | 3000 m, +15°C offset | 12.7 | 7.4 | yes |
| medium_hex | cold −10°C | 10.9 | 5.7 | yes |
| medium_hex | 8 m/s wind | 15.5 | 6.8 | yes |
| vtol_wing | sea level 25°C calm | 130.1 | 45.8 | yes |
| vtol_wing | 3000 m, +15°C offset | 112.3 | 47.0 | yes |
| vtol_wing | cold −10°C | 91.1 | 32.0 | yes |
| vtol_wing | 8 m/s wind | 130.1 | 31.0 | yes |

## Mission feasibility examples

- **100 km railway line, 1 VTOL-wing, 20 m/s, 4 m/s wind:** 2 sorties, 60 km/sortie, 1.5 h flight + 8 min turnaround each. With N drones the line is split by arc-length (ops/tasks.py).
- **1 km² field, 10 small quads, 30 m swath, 8 m/s:** 33 km total track, 3.3 km/drone → 1 sortie(s), wall time 7 min (deadline 240 min: MET).

Speed capability = `v_max` per airframe; best-endurance and best-range speeds are derived from the power curve, not assumed.

**Model limits (honest):** VTOL transition/hover energy and extra battery mass are NOT modelled (derate the fixed-wing/VTOL numbers 15-25%); nano result sits at the v_max boundary; wind uses constant speed (no gusts/turn losses); battery = simple DoD/C-rate/temperature factors, not a cell model.
