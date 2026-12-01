# Surveillance demonstrator — situation report
*simulated mission time 180.1 s — mission Ma5aa3c*

**Mission progress:** 10/10 tasks (100.0%)  |  **Ledger:** VERIFIED (SHA-256+Ed25519) (155 events)  |  **Comms:** ground link UP, GPS ok, mode AUTO, forged messages rejected 10053

## Findings (geo-tagged)
| # | Kind | Local (m) | GPS | Photo | By | t (s) |
|---|---|---|---|---|---|---|
| 1 | fence_breach | [9.8, -23.0] | 26.760392, 83.373299 | 6890962ce9 | D5 | 12.9 |
| 2 | vehicle | [-47.7, -59.3] | 26.760065, 83.372720 | c7be4922f7 | D1 | 18.4 |
| 3 | intruder | [41.1, -72.3] | 26.759947, 83.373613 | a1c7b92505 | D6 | 20.5 |
| 4 | heat_signature | [-116.2, -69.7] | 26.759971, 83.372032 | 803fa8267e | D4 | 33.7 |
| 5 | cache | [-102.3, -46.8] | 26.760178, 83.372171 | 1502470b7b | D4 | 36.0 |
| 6 | person | [-119.3, 1.1] | 26.760610, 83.372001 | 42c2c1d05b | D4 | 42.8 |
| 7 | unknown_uav | [-20.9, 55.1] | 26.761097, 83.372990 | 8b151f85f0 | D0 | 52.8 |
| 8 | smoke | [-124.6, -10.8] | 26.760503, 83.371947 | 28af346811 | D8 | 73.6 |

## Evidence — 34 delivered & sha-256 verified, 3 pending, 0 rejected

## Incidents
| t (s) | Drone | Event | Detail |
|---|---|---|---|
| 0.1 | D10 | RTH_SYNC | 10|nodes=2|reports=0 |
| 0.1 | D11 | RTH_SYNC | 11|nodes=2|reports=0 |
| 50.9 | D3 | KEY_REVOKED | 5|t=50.9 |
| 51.7 | D0 | KEY_REVOKED | 5|t=51.7 |
| 51.8 | D0 | KEY_REVOKED | 5|t=51.8 |
| 51.8 | D1 | KEY_REVOKED | 5|t=51.8 |
| 51.8 | D2 | KEY_REVOKED | 5|t=51.8 |
| 51.8 | D4 | KEY_REVOKED | 5|t=51.8 |
| 51.8 | D6 | KEY_REVOKED | 5|t=51.8 |
| 51.8 | D7 | KEY_REVOKED | 5|t=51.8 |
| 51.8 | D8 | KEY_REVOKED | 5|t=51.8 |
| 51.8 | D9 | KEY_REVOKED | 5|t=51.8 |
| 51.8 | D10 | KEY_REVOKED | 5|t=51.8 |
| 51.8 | D11 | KEY_REVOKED | 5|t=51.8 |
| 55.1 | D0 | BATTERY_ROTATE | 0|bat=29 |
| 55.1 | D1 | BATTERY_ROTATE | 1|bat=29 |
| 78.5 | D0 | RTH_SYNC | 0|nodes=81|reports=9 |
| 85.2 | D1 | RTH_SYNC | 1|nodes=92|reports=8 |
| 86.7 | D3 | THREAT_CONFIRMED | T1|k=2 |
| 86.8 | D0 | THREAT_CONFIRMED | T1|k=2 |
| 86.8 | D1 | THREAT_CONFIRMED | T1|k=2 |
| 86.8 | D2 | THREAT_CONFIRMED | T1|k=2 |
| 86.8 | D4 | THREAT_CONFIRMED | T1|k=2 |
| 86.8 | D5 | THREAT_CONFIRMED | T1|k=2 |
| 86.8 | D6 | THREAT_CONFIRMED | T1|k=2 |
| 86.8 | D7 | THREAT_CONFIRMED | T1|k=2 |
| 86.8 | D8 | THREAT_CONFIRMED | T1|k=2 |
| 86.8 | D9 | THREAT_CONFIRMED | T1|k=2 |
| 86.8 | D10 | THREAT_CONFIRMED | T1|k=2 |
| 86.8 | D11 | THREAT_CONFIRMED | T1|k=2 |
| 90.1 | D10 | DRONE_LOST | 3|t=90.1 |
| 115.9 | D0 | DRONE_LOST | 3|t=115.9 |
| 115.9 | D1 | DRONE_LOST | 3|t=115.9 |
| 115.9 | D2 | DRONE_LOST | 3|t=115.9 |
| 115.9 | D4 | DRONE_LOST | 3|t=115.9 |
| 115.9 | D5 | DRONE_LOST | 3|t=115.9 |
| 115.9 | D6 | DRONE_LOST | 3|t=115.9 |
| 115.9 | D7 | DRONE_LOST | 3|t=115.9 |
| 115.9 | D8 | DRONE_LOST | 3|t=115.9 |
| 115.9 | D9 | DRONE_LOST | 3|t=115.9 |

## Drones
| Drone | State | Battery | Compromised |
|---|---|---|---|
| D0 | landed | 100.0% | False |
| D1 | landed | 100.0% | False |
| D2 | landed | 82.0% | False |
| D3 | destroyed | 81.3% | False |
| D4 | landed | 100.0% | False |
| D5 | landed | 94.9% | True |
| D6 | landed | 86.6% | False |
| D7 | landed | 100.0% | False |
| D8 | landed | 100.0% | False |
| D9 | landed | 94.7% | False |
| D10 | landed | 100.0% | False |
| D11 | landed | 100.0% | False |

## Tamper-evidence
root sha-256 `fedd21a89b4ff2d9840a2e7521077ad9ba82e9b496d9f8849f8efd6aad86702c`  
Ed25519 signature `cea0ceafd1332d6d77c0f9b5e2aded16c888151ad3380e1cbbc01bab1ed7cc12…`  
verify: `python -c "import json,ops.sitrep as s; print(s.verify(json.load(open('situation_report.json'))))"`
