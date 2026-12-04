# Demo: how to show that all 14 points work in EVERY sector

**Idea.** The 14 points are capabilities of the core swarm OS. F1-F9 / 1-4 / M, K ... are only *triggers*. To prove a point
for a customer's sector, run the *same* scenario with that sector's own plugin (its mission geometry, airframe, anomaly types,
AI slot) and show the measured result.

## 1. Live in the 3D simulation (2 minutes per sector)
1. `python main.py`
2. **F9** - pick the sector (a yellow outline shows its area/corridor; title + group/sector appear). Camera frames the arena.
3. **F1** - launch. One command, no stick input (point 2). **P** - open the 14-point panel for this sector (PASS + what was measured).
4. Then, in this order, each key shows one group of points:
   `F8` anomaly of THIS sector's own type -> alert + photo + GPS (2, 3, 8) | `F2` GPS + ground link cut (5, 6, 7) |
   `F3` threat -> 2 drones shadow it (9, 12) | `F4` kill / hack -> re-auction < 1 s, key revocation (7, 9) |
   `F6` battery fail -> relief drone (4) | `F7` Auto/Offline/Online (5) | `F5` RTH + data sync.
5. **F9** again -> next sector, **F1**: same keys, different mission. Civilian and defence builds list only their own sectors.
6. `1`-`4`, `M`, `O`, `T/Y`, `K` etc. are the classic manual demo; pressing them pauses mission-ops (F1 resumes).
   `C` re-frames the camera.

## 2. Evidence file for a meeting (no window needed)
`python tools/sector_matrix.py` -> `reports/sector_matrix.html` (open in any browser): rows = 13 sectors, columns = 14 points,
hover = measured value. Each row is a separate scripted run: mission start, anomaly, GPS + link cut, forged message, 2 drones
destroyed, battery failure. `reports/sector_matrix.md/json` are the same data. One sector: `--plugin civil.railway`.

## 3. Scale proof (sector independent)
`reports/mesh_100.md` (100-drone mesh), `reports/attrition_20_kill6.md` (20 -> 14), `reports/dashboard.html` (8-10 drone replay),
`reports/REQUIREMENTS_STATUS.md` (14/14 via `python tools/verify_requirements.py`).

## Honest scope
Simulation evidence. Points 11/12 in the matrix are structural (a recorded run exists / a plugin is mapped), not performance numbers.
Hardware numbers (real RF, real batteries) need flight tests.

## Why F5-F9 used to throw the window into a corner (fixed)
Ursina's built-in hot-reloader owns F5 (reload code), F6, F7, F8 and F9 (toggle hot-reload). It re-runs the script and shrinks the
window ("set size to (768, 432)", "reloaded in:"). main.py now disables it, so F1-F9 belong to SwarmOS only.
