# SwarmOS SITL Validation and Launch Guide

This guide uses the repository's existing CLI and keymap. Validation is simulation-only. The PX4 launcher is restricted to local loopback telemetry and does not arm vehicles or send flight commands.

## 1. Install and validate

From the repository root in PowerShell:

```powershell
python -m pip install -r requirements.txt
python -m pip install -r requirements-gcs.txt
python -m pip install pytest
python tests/run_sitl_validation.py
```

The runner prints one PASS/FAIL/SKIP table for both modes. It checks kinematics, authenticated TDMA join/leave and slot uniqueness, EKF/GPS rejection, 6-DoF turn banking, stall protection and wind-gust attitude recovery, link autonomy, store-and-forward, UWB navigation, the local C++ navigation/safety code, sector actions and package isolation. SKIP means an optional external dependency or device is unavailable; it is not a successful physical-camera or PX4 test.

## 2. Start the interactive simulator and its GCS

The one-click Windows launcher builds an isolated package, starts the dashboard on port 8000, and waits for telemetry.

Civilian mining:

```powershell
.\scripts\launch_sitl.ps1 -Mode CIVILIAN -Sector MINING -Interactive
```

Defence ISR (the packaged plugin is `def.recon`, sector `surveillance`):

```powershell
.\scripts\launch_sitl.ps1 -Mode DEFENCE -Sector ISR -Interactive
```

`-Interactive` connects the `main.py` Ursina simulation to the local GCS. It uses `config.SWARM_SIZE` and runs until its window is closed. Without `-Interactive`, the launcher instead starts the timed, headless GCS SITL publisher; `-Drones` and `-Seconds` apply to that mode.

The dashboard is at [http://127.0.0.1:8000](http://127.0.0.1:8000); live browser updates use `/ws`. Its action buttons create operator-review requests, not direct flight commands. To stop the GCS, use the PID printed by the launcher:

```powershell
Stop-Process -Id <GCS-PID>
```

### Manual GCS and headless SITL commands

Build a package from the repository root:

```powershell
python build_packager.py --mode CIVILIAN --sector MINING
```

In another terminal, launch the packaged GCS:

```powershell
Set-Location dist\swarmos-civilian-mining\gcs_client
python -m gcs_dashboard.app --manifest manifest.json --host 127.0.0.1 --port 8000
```

From the repository root, publish a real-time headless swarm to it:

```powershell
python -m gcs_dashboard.sitl --manifest dist\swarmos-civilian-mining\gcs_client\manifest.json --gcs-url http://127.0.0.1:8000 --seconds 120 --drones 8 --realtime
```

For Defence ISR, substitute `--mode DEFENCE --sector ISR` when building and use `dist\swarmos-defence-isr\gcs_client\manifest.json`.

## 3. Verify keyboard controls in the Ursina window

The GUI's profile is selected through `SWARMOS_BUILD_MODE`; `SWARMOS_SECTORS` can restrict the development simulator to the selected sector. These are not named `BUILD_MODE` in the current Python CLI.

Civilian:

```powershell
$env:SWARMOS_BUILD_MODE = 'CIVILIAN'
$env:SWARMOS_SECTORS = 'mining'
python main.py
```

Defence ISR:

```powershell
$env:SWARMOS_BUILD_MODE = 'DEFENCE'
$env:SWARMOS_SECTORS = 'surveillance'
python main.py
```

With the interactive launcher, these environment settings and the GCS URL are set for the UI process automatically.

### Global and context-aware keys

| Key | Expected simulator behavior |
|---|---|
| `F1` | Upload/start the selected sector mission. |
| `F2` | Toggle GPS **and** ground-link dropout; mission continues using onboard navigation/mesh. |
| `F3` | Spawn a simulated threat for non-kinetic tracking/inspection behavior. |
| `F4` | Simulate a drone loss or compromised-node event. |
| `F5` | Start return-to-home. |
| `F6` | Simulate low battery and relay/rotation. |
| `F7` | Cycle gateway/offline operation mode. |
| `F8` | Spawn a sector anomaly for simulated detection. |
| `F9` | Cycle the available sector/use-case. |
| `I` | Toggle P2P/offline mesh mode and TDMA scheduling. |
| `Q` | Toggle GPS dropout while keeping the ground link. |
| `V` | Toggle ground-link loss while onboard autonomy remains active. |
| `S` | Join a grounded reserve node to the mesh and launch if eligible. |
| `R` | Queue staggered return-to-home/landing. |
| `D` | Cycle fleet profile: quadcopter, fixed-wing, jet. |
| `B` | Simulate a low-battery task handoff to a reserve. |
| `X` / `Z` | Select the previous / next sector. The HUD action labels refresh. |
| `A` / `N` / `W` | Run the selected sector's context actions 1 / 2 / 3. |

`A/N/W` are the actual Ursina key bindings in [ops/keymap.py](./ops/keymap.py). `Alt+1..3` are the separate browser shortcuts for the GCS review buttons; they do not replace the simulator bindings.

### Legacy manual controls

| Keys | Expected behavior |
|---|---|
| `M`, `1`–`4` | Select manual/collective behavior and formation. |
| `O` | Toggle the simulation obstacle. |
| `T` / `Y` | Simulated threat flee / surround behavior. |
| `K` | Simulate drone loss. |
| `H` | Toggle coverage heatmap. |
| `L` | Run the legacy landing sequence. |
| `J` / `U` | Toggle jammer / cycle jammer mode. |
| `E` / `G` | Show navigation error / toggle GNSS-denied simulation. |
| `C` / `P` | Reframe camera / toggle proof panel. |

Suggested key sequence: press `F1`; confirm the selected mission and fleet movement; use `X/Z` to verify the sector and HUD labels; press `A`, `N`, and `W` and check the on-screen result notifications; press `Q` and then `V` to observe GPS and link mode changes; press `S` to join a reserve; finish with `R` or `F5`. `F2` combines the two dropout tests if a single combined test is preferred.

On the GCS, verify the live map, battery and mode list, alert feed, and exactly three manifest-provided action buttons. In `-Interactive` mode, the same GUI drone telemetry is sent to the GCS. In headless mode, the standalone `gcs_dashboard.sitl` process supplies that telemetry. GCS button requests remain marked `requires_operator_review`.

The interactive simulator advances a six-axis rigid-body model (position, velocity, Euler attitude and body rates) with profile-specific inertia, aerodynamic drag, wind disturbance and cascaded attitude/rate control. In the GCS, select an aircraft in the Attitude panel to inspect its roll, pitch and yaw on the artificial horizon; attitude telemetry is published in degrees.

## 4. Optional PX4 + Gazebo SITL in WSL2/Ubuntu

Install and build PX4-Autopilot with its Gazebo prerequisites first. Install MAVSDK-Python in the Python environment used by WSL:

```bash
python3 -m pip install mavsdk
```

Then run from the repository checkout in WSL:

```bash
export PX4_DIR="$HOME/PX4-Autopilot"
export DRONES=4
export PX4_MODEL=x500
export MAVSDK_ADDRESS=udpin://127.0.0.1:14540
./scripts/launch_px4_sitl.sh
```

The script invokes PX4's `Tools/simulation/gz/sitl_multiple_run.sh` and opens a read-only `MavsdkBackend` telemetry monitor. It accepts only loopback UDP addresses and does not arm or issue setpoints. The monitor attaches to the configured MAVSDK address; multi-vehicle endpoint mapping depends on the PX4 build and is not inferred by this script.

## Validation boundaries

The repository does not include trained `best.pt` weights, a physical camera, OpenCV-contrib, MAVSDK, or a PX4/Gazebo installation in every environment. The automated suite therefore validates sector filtering and the headless detector, tests the ArUco `solvePnP` call shape with a deterministic stub, and marks unavailable external inference/hardware checks as SKIP. No result from this guide certifies real-world flight safety.
