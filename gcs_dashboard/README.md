# SwarmOS Ground Control Station

The GCS reads a package's `manifest.json`, keeps current telemetry for the active fleet, persists detection/analytics events in SQLite, and broadcasts updates to connected browsers over WebSocket. The three sector actions are requests for operator review; this dashboard does not directly command flight controls.

## Run from a package

Install the optional dashboard dependencies once:

```powershell
python -m pip install -r requirements-gcs.txt
```

In the package's `gcs_client` directory:

```powershell
python -m gcs_dashboard.app --manifest manifest.json --host 127.0.0.1 --port 8000
```

Open `http://127.0.0.1:8000`. Keep the server on loopback unless the deployment provides its own authenticated network boundary.

## SITL live telemetry

From the repository root, with the GCS running in another terminal:

```powershell
python -m gcs_dashboard.sitl --manifest dist\swarmos-civilian-mining\gcs_client\manifest.json --gcs-url http://127.0.0.1:8000 --seconds 60 --drones 8 --realtime
```

Without `--realtime`, the simulator runs as fast as possible and is useful for short automated checks. The interactive Ursina simulator can publish to the local GCS when `SWARMOS_GCS_URL=http://127.0.0.1:8000` is set before running `python main.py`.

## Telemetry and offline detections

Send telemetry to `POST /api/telemetry` or `POST /api/telemetry/batch`. Send buffered vision events to `POST /api/detections/batch`; `ops.store_forward.StoreForwardClient` writes events durably while offline and acknowledges/removes them only after the GCS confirms receipt. Supply its `mode_provider` from the onboard autonomy manager so delivery resumes only in `LINK_ACTIVE`.
