# SwarmOS architecture — Core + Modular Plugins (brief A–D)

## Naam-conflict (pehle padho)
Repo mein **Mode A / Mode B = brain mode** (A: collective boids, B: individual RL agent, key `M`). Tumhare brief mein
**Mode A / B = Military / Civilian product**. Dono alag axes hain, isliye product axis ko **PROFILE** kaha gaya:

| Tumhara term | Code mein | Folder |
|---|---|---|
| Mode A (military) | `DEFENCE` profile | `plugins/defence/` |
| Mode B (civilian) | `CIVILIAN` profile | `plugins/civilian/` |
| dev/demo | `FULL` | dono |

Aliases `A`, `MILITARY`, `B`, `CIVIL` accepted (`profiles.py`). Brain mode untouched.

## Kya badla — aur kya NAHI (architecture change nahi, additive hai)
Existing modules (navigation, dag_*, boids, rl, spectrum ...) ko delete/rename nahi kiya; sirf small additive hooks:
`navigation.py` (sensor grade + GNSS guard hook), `dag_consensus.py` (key revocation), `config.py` (new constants), `main.py` (F1–F9 overlay).

```
                    ┌────────────────────────── SwarmOS CORE (har drone pe) ──────────────────────────┐
 sensors/PX4  ───▶  │ navigation.py + nav_modes.py (EKF, FULL/DEGRADED/DENIED, GNSS guard, terrain_match) │
 (px4_adapter)      │ ops/ engine (CBAA bidding, self-heal, link-loss autonomy, RTH, battery rotation)  │
                    │ mesh (HMAC+Ed25519) · dag_consensus (SHA-256+Ed25519 ledger) · trust.py           │
                    │ endurance.py · boids/collision-avoid · formation                                  │
                    └───────────────▲──────────────────────────────────────────────▲───────────────────┘
                       plugin registry (plugins/__init__.py)                custom AI runtime (custom_ai.py)
                    ┌───────────────┴──────────────┐                      ┌────────┴─────────┐
                    │ plugins/civilian/*  (Mode B) │  XOR (per build)     │ signed .swai     │
                    │ plugins/defence/*   (Mode A) │                      │ model packages   │
                    └──────────────────────────────┘                      └──────────────────┘
```

## Mode A/B ek software mein, load bina — kaise
1. **Core hamesha chhota**: formation, collision avoidance, battery mgmt, mesh, nav, ledger. Core kabhi kisi group package ko import nahi karta (test: `test_core_never_imports_plugin_groups_directly`).
2. **Separate builds** (`python build_variant.py civilian|defence|full`): doosre group ka folder, uske docs/tests aur vendor tool build mein copy hi nahi hote; `_build_flags.py` profile lock karta hai (env override ignore); `MANIFEST.sha256` + leak-scan (excluded-group markers mile to build FAIL). Civilian build mein `import plugins.<defence>` = `ModuleNotFoundError` (test verified).
3. **Plug-and-play modules**: `deploy/` mein `Dockerfile.core`, `Dockerfile.civilian`, `Dockerfile.defence` + compose. Customer ko `swarmos-core` + sirf apna plugin image. (Docker files yahan build/test nahi hue — Docker is environment mein nahi tha.)
4. **C++ side**: `cpp/nav_core.hpp` mein *real* compile-time flags `-DSWARMOS_MODE_CIVILIAN` / `-DSWARMOS_MODE_DEFENCE` (altitude ceiling 120/350 m, defence features compile-out).

**Honest limit:** Python mein true compile-time flag nahi hota — separation = *files ka build mein hona/na hona*. Reverse-engineering se bachne ke liye Cython/Nuitka compile alag packaging step hai (yahan nahi kiya).

## Load / battery impact (brief F)
Civilian build mein defence code *loaded* nahi hota (na memory, na CPU). Ops engine ka cost: heartbeat 5 Hz + CBAA sirf change/0.4 s par; signature sirf CBAA/THREAT/MISSION par; Ed25519 verify cached. 100-drone sim 300 s ≈ 95 s wall (pure Python, single core).
