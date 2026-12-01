# Custom AI per customer / per drone type — kahan, kaise (brief G)

**Product = `swarmos-core` + use-case plugin + signed model package (`.swai`).** Mining customer ko sirf mining-capable drones
(`fleet.compose('<mining plugin id>', inventory, n)` — tags `lidar`+`gas_sensor`) + mining plugin + uska custom AI.

## Package aur load checks (`custom_ai.py`, tests: `tests/test_profiles.py`)
`ModelManifest` (model_id, version, vendor, customer, use_case, runner, ram_mb, mflops, inputs/outputs, expires, weights_sha256) +
weights blob + **vendor Ed25519 signature**. Load par: (1) vendor key tumhare `Keyring` mein, signature valid (2) weights hash match
(3) license: customer match + expiry (4) hardware tier fit. Package mein **arbitrary code nahi** — weights data hain; chalane wale
`Runner` classes (`threshold`, `linear`) core mein registered hain. Naya model type (CNN etc.) = signed plugin update jo naya runner register kare.

## Hosting — AI kahan chalta hai
| Airframe tier | RAM / budget | Kya chalta hai |
|---|---|---|
| nano | 8 MB / 5 MFLOPs | tiny threshold models onboard |
| small (RPi/Jetson-Nano class) | 512 MB / 400 MFLOPs | small models onboard |
| medium (Orin NX class) | 4 GB / 6 GFLOPs | full model onboard |
| heavy-lift | 16 GB / 30 GFLOPs | full model onboard |
| gateway drone | 16 GB | model jo chhote drone mein na fit ho (feature vectors mesh se) |
| cloud | — | training/retraining + offline analytics ONLY — real-time inference kabhi cloud pe nahi |
`resolve_host()` decide karta hai: onboard / gateway / cloud-analytics / reject. Link cut ho to gateway-hosted model ka fallback = default distance-trigger detector (mission chalta rehta hai).

## Engine hook
`eng.detector = custom_ai.as_detector(runtime, model_id, feature_fn)` — anomaly tabhi alert hoti hai jab model `detect=True` de (test: 20 ppm site ignore, 120 ppm site alert).

## Training data (tum baad mein train karoge)
`DataRecorder` mission frames (pose + sensor features + label) jsonl mein likhta hai — mining data se customer-specific training ke liye. Training code yahan nahi hai.

## Deploy layout (suggested)
`/opt/swarmos/core` · `/opt/swarmos/plugins/<group>` · `/opt/swarmos/models/<customer>/<model>.swai` · `/opt/swarmos/keys/vendor.pub`.
