# Drift budget (GNSS denied)

Sensor grade multipliers (config.SENSOR_GRADE): {'imu_only': 5.0, 'vio': 1.0, 'tactical': 0.15}

12 drones, 900 s denied flight at ~13 m/s, terrain relief ~25 m, altimeter noise 1 m; 3 seeds averaged.

| Configuration | 60 s | 180 s | 300 s | 600 s | 900 s | worst-case (max drone) @900 s |
|---|---|---|---|---|---|---|
| IMU only (poor-grade inertial) | 9.1 m | 45.8 m | 93.3 m | 239.5 m | 409.7 m | 1126.9 m |
| IMU + VIO / optical flow | 6.5 m | 15.3 m | 27.0 m | 62.1 m | 100.6 m | 236.1 m |
| + terrain/map matching (TERCOM-style) | 3.9 m | 4.0 m | 4.3 m | 4.3 m | 4.0 m | 12.7 m |
| + swarm ranging, anchor drones (tactical IMU) | 3.6 m | 3.3 m | 3.7 m | 3.6 m | 4.7 m | 8.1 m |

![drift](drift_budget.png)

**Reading it honestly:** pure inertial/VIO error grows without bound; terrain matching resets it to a bounded floor (limited by map resolution and altimeter noise, and it needs terrain relief — flat terrain gives no fix); cooperative ranging with better-sensor anchor drones shrinks it further but anchors themselves also drift unless they get absolute fixes. Model is a velocity-domain drift model, not a strapdown INS — see module docstring.