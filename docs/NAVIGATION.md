# Navigation layer — FULL / DEGRADED / DENIED, spoof guard, drift budget (brief H)

| Mode | Sensors fused | Fix noise |
|---|---|---|
| FULL | GPS + RTK (internet/gateway corrections) + VIO/IMU | 0.03 m |
| DEGRADED | GPS only (no internet) + VIO/IMU | 0.10 m |
| DENIED | VIO + IMU + baro + optical flow (+ UWB peers, + terrain-map fixes) | drifts, bounded by fixes |

Code: `navigation.py` (4-state Kalman, velocity-domain INS/VIO model) · `nav_modes.py` (mode supervisor + `GNSSGuard`) ·
`terrain_match.py` (TERCOM-style absolute fix) · `drift_budget.py` · `ops/gps_dropout.py`.
**Seamless switching:** mode change filter reset nahi karta, mission ko touch nahi karta — sirf measurement mix badalta hai.

## GPS trust check (spoofing)
1. Innovation gate (chi², filter covariance) — jump spoof.
2. GNSS-vs-INS/VIO displacement test (2 s + 10 s windows) — slow drag-off spoof.
3. Rollback to pre-spoof snapshot + INS replay; GNSS ignored 15 s; re-trust after 20 consistent fixes.
Tests: `tests/test_nav_modes.py` (no false alarm on honest GPS across seeds; drag-off 0.8 m/s detected < 4 s, final error < 2 m vs unguarded > 15× worse; GPS return after long denial accepted).
Bug found & fixed while testing: RTK on/off flip made old fixes look inconsistent (sigma per fix is now stored).
**Limit:** spoof slower than INS drift noise-floor is undetectable by this test; both-denied+spoofed needs swarm UWB / terrain cross-check.

## Vehicle-profile flight constraints

The Ursina movement loop applies the selected `D` vehicle profile to horizontal
velocity. `QUADCOPTER` supports zero-speed hover and holonomic commands;
`FIXED_WING` and `JET` maintain minimum airspeed and limit heading changes to
their configured minimum turn radii. The jet profile uses a higher speed limit
and wider turn/loiter radius. These are simulation-scale kinematic constraints,
not validated aircraft performance data.

## Drift budget (12 drones, 900 s GNSS-denied, 3 seeds; reports/drift_budget.md + .png)
| Configuration | 60 s | 180 s | 300 s | 600 s | 900 s | worst drone @900 s |
|---|---|---|---|---|---|---|
| IMU only (poor-grade inertial) | 9.1 m | 45.8 m | 93.3 m | 239.5 m | 409.7 m | 1126.9 m |
| IMU + VIO / optical flow | 6.5 m | 15.3 m | 27.0 m | 62.1 m | 100.6 m | 236.1 m |
| + terrain/map matching | 3.9 m | 4.0 m | 4.3 m | 4.3 m | 4.0 m | 12.7 m |
| + swarm ranging + anchor drones | 3.6 m | 3.3 m | 3.7 m | 3.6 m | 4.7 m | 8.1 m |

Map matching ke fixes se error ~4 m ke andar **bounded** rehta hai. Report mein likhne layak: "inertial/VIO error unbounded grows; terrain matching bounds it; limitation = needs terrain relief + DEM resolution."
**Model note:** velocity-domain drift model, grade multipliers `config.SENSOR_GRADE` (imu_only 5×, vio 1×, tactical 0.15×) — full strapdown INS nahi; absolute numbers assumption-dependent, relative comparison valid.

## 100-drone GPS + network dropout demo (`python -m ops.gps_dropout --n 100`; reports/gps_dropout_100.png/json)
Formation-patrol (5 legs, ~1.3 km, 6 m/s); GPS + ground/internet link cut t=90 s → restored t=210 s; mesh stays up.
| Metric | Result |
|---|---|
| Position error before cut (mean) | 0.05 m |
| Peak mean / peak worst-drone error during 120 s denial | 0.61 m / 1.06 m |
| Recovery time after GPS return (mean err ≤ max(2×baseline, 0.3 m)) | 0.2 s |
| Mission waypoints reached | 100 % (6/6) |
| Airborne at end | 100/100 |
| Formation error (nearest-neighbour spacing RMS) before / during denial | 1.25 m / 2.39 m (spacing 10 m) |
| Min 3-D separation | 0.62 m; 6 sub-1 m events in 300 s (launch assembly + corner turns) — collision avoidance is improvable |
**Honest:** 120 s denial with VIO-grade sensors is a *short* flight; error would grow with longer denial (see drift table). Wind = mean + OU gusts; sim is kinematic (no rotor dynamics).
