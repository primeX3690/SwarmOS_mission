# Target applications → runnable plugin  (brief point 12)

Run any row headless: `python -m ops.headless --profile <civilian|defence> --sector <sector>` — add `--plugin` when a sector has more than one.
Window demo: `SWARMOS_BUILD_MODE=<...> SWARMOS_SECTORS=<sector> python main.py` (keys: `docs/DEMO_SCRIPT.md`).

| Target application | Plugin(s) | Sector value | What it exercises |
|---|---|---|---|
| Border and infrastructure surveillance | `def.recon`, `civil.linear_patrol`, `civil.perimeter` | `surveillance`, `utilities`, `security` | long-corridor / perimeter patrol, GPS+link loss, anomaly + photo + GPS alert, relief drones |
| ISR research | `def.recon`, `def.contain_track`, `def.overwatch` | `surveillance`, `convoy_security` | threat tracking at stand-off, jammer/spoof resilience, signed ledger of every observation |
| Military base monitoring | `civil.perimeter`, `def.overwatch` | `security`, `convoy_security` | perimeter loop, intruder anomalies, tamper-evident record |
| Search and rescue | `civil.sar` | `rescue` | thermal survivor detection (size/ΔT/persistence gated), fine swath, comm-loss continuity |
| Disaster assessment | `civil.sar`, `civil.building_inspection`, `civil.government` | `rescue`, `building_inspection`, `government` | damaged-infrastructure photos, area coverage record, situation report (`ops/sitrep.py`) |
| Critical infrastructure protection | `civil.railway`, `civil.linear_patrol`, `civil.perimeter`, `civil.mining` | `railway`, `utilities`, `security`, `mining` | rail/grid corridors, site perimeter, equipment faults, offline operation |
| Agriculture (spraying, crop inspection) | `civil.agri` | `agri` | `civil.agri` spray missions: polygon-clipped rows, rate control, tank budgeting (`ops/spray.py`) |

Evidence of each runs in `reports/dashboard.html` (surveillance demonstrator) and `reports/REQUIREMENTS_STATUS.md`.
