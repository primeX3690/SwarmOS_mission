# 2-minute demo — Ursina (`python main.py`) — brief J

Pehle koi bhi key press ke baad drones takeoff karte hain. F-keys (purani keys untouched):

| Key | Trigger | Kya dikhega (HUD left-bottom) |
|---|---|---|
| **F9** | use-case chuno (profile ke plugins) | notification: plugin name |
| **F1** | 1. Mission Upload | drones khud area split karke nikalte hain (CBAA bidding, signed operator command) · `Tasks n/m` |
| **F2** | 2. GPS + Ground Link CUT | `Ground Link: JAMMED \| Mesh Link: ACTIVE (FHSS)` · `GPS: OFF (Jammed) \| Nav: VIO + UWB Ranging` · NAV DENIED n — mission chalta rehta hai |
| **F3** | 3. Threat Spawn | k independent reports → `THREAT_CONFIRMED` (ledger) → 2 best-scored drones standoff ring pe track/contain (non-kinetic), baaki surveillance; diverted drones ke tasks re-auction |
| **F4** | 4. Drone Kill / Hack (alternate) | kill: peers < 1 s mein detect, task claim; hack: captured-key drone → reputation → quorum → key revoked, `Compromised Units` badhta hai |
| **F5** | 5. Auto RTH | sab base wapas, landing par `RTH_SYNC` ledger/data sync (mission khatam hone par khud) |
| F6 | Battery stress | 2 drones low → task release → RTH → relief drone resume |
| F7 | Mode switch | AUTO → OFFLINE (P2P mesh only) → ONLINE (`ONLINE via Gateway Dn`, nav FULL/RTK) |
| F8 | Anomaly spawn | red marker; fly-over par `ANOMALY DETECTED \| Photo Captured [hash] \| Location: (x, z) Sent` |

HUD lines: `Profile | Alt` · `Ground Link / Mesh Link` · `GPS | Nav source | NAV FULL/DEGRADED/DENIED` · `Mode: ONLINE/OFFLINE` ·
`Tasks | DAG Ledger nodes | Consensus: VERIFIED (SHA-256+Ed25519)`. Radio waves 3-D mein render nahi hote (sirf indicators), altitude number HUD par.

Headless (bina window): `python -m ops.headless` / tests `tests/test_ops.py` har trigger ko assert karte hain.
**Intercept shabd ka matlab:** yahan 'intercept' = *standoff track/contain* — koi strike/ram/weapon logic codebase mein nahi hai.
