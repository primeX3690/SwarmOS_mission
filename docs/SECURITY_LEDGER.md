# Secure DAG ledger + captured-drone defence (brief K)

**Sirf important events** ledger mein (SHA-256 hash + Ed25519 signature, real-time control loop mein nahi):
`MISSION_CMD` (operator-signed command ka hash) · `THREAT_CONFIRMED` · `DRONE_LOST` / `KEY_REVOKED` · `TASK_DONE` · `ANOMALY` (photo hash + location) · `BATTERY_ROTATE` / `RELIEF_LAUNCH` · `RTH_SYNC`.
Ledger status HUD par: `Consensus: VERIFIED (SHA-256+Ed25519)` (`validate_full_dag`). Ledger sync neighbours ke saath random pairs (mesh).

## Layers (code: ops/mesh.py, trust.py, dag_consensus.py)
| Attack | Defence | Test |
|---|---|---|
| Outsider forged message / mission | MAC (group key) + Ed25519 sig; operator command operator-key se | `test_forged_*` |
| Forged DAG event | signature verify (existing) | existing tests |
| **Captured drone, valid key, jhootha position** | UWB-range plausibility (tolerance = nav-sigma + motion age) → reputation → signed `RevocationVote` → quorum (2f+1, BFT) → `RevocationCert` (self-verifying) → ledger rejects NEW nodes ts ≥ since | `test_captured_*` |
| f colluders (< quorum) revoke honest drone | quorum math | `test_colluders_below_quorum...` |
| Single captured reporter invents/hides a threat | k = f+1 independent signers | `test_single_captured_reporter...`, `test_threat_claim_needs_k...` |
Bugs found while testing & fixed: stale-position claims caused false honest-drone revocation (tolerance now includes claim age × speed); revoked-author nodes relayed by honest peer no longer penalise the relay.

**Quorum choice (`config`/`OpsConfig.max_captured`, default 1 → quorum 3):** global BFT quorum (2f+1 of the whole roster) cannot be gathered in a spread-out swarm because UWB witnesses are local (found in the 8-drone demo: only 3 drones could range the hacked one). Design f = how many captured drones you tolerate; raise it with swarm density. Dead drones still count in the enrolled roster (attrition makes large quorums unreachable).

**Honest limits:** `since` = median of votes; attacker can backdate timestamps before `since`. ≥ quorum colluders break the scheme. Plausibility works only on physically cross-checkable claims (position/range). Group MAC key is a demo constant (`config.HOP_KEY`) — provision per mission in real use.
