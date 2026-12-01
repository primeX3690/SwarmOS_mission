# Use-case catalogue (FULL tree only)

| Profile | Plugin id | Use-case | Mission | Needs |
|---|---|---|---|---|
| Civilian (B) | `civil.agri` | Precision agriculture scouting | `area_coverage` | camera_ms |
| Civilian (B) | `civil.building_inspection` | Building facade & roof inspection | `corridor` | camera_rgb |
| Civilian (B) | `civil.corporate` | Corporate campus / warehouse audit | `area_coverage` | camera_rgb |
| Civilian (B) | `civil.delivery` | Parcel / medical delivery | `corridor` | camera_rgb, payload_bay |
| Civilian (B) | `civil.government` | Municipal / government area survey | `area_coverage` | camera_rgb |
| Civilian (B) | `civil.linear_patrol` | Power-line / pipeline patrol (utilities) | `corridor` | camera_rgb |
| Civilian (B) | `civil.mining` | Mining survey & safety monitoring | `area_coverage` | lidar, gas_sensor |
| Civilian (B) | `civil.perimeter` | Shipyard / port / site perimeter patrol | `corridor` | camera_rgb, thermal |
| Civilian (B) | `civil.railway` | Railway autonomous track patrol | `corridor` | camera_rgb, thermal |
| Civilian (B) | `civil.sar` | Search & rescue sweep | `area_coverage` | thermal |
| Defence (A) | `def.contain_track` | Threat track & contain (non-kinetic) | `area_coverage` | camera_eo, thermal |
| Defence (A) | `def.overwatch` | Convoy / asset overwatch | `formation_patrol` | camera_eo |
| Defence (A) | `def.recon` | ISR area reconnaissance | `area_coverage` | camera_eo, thermal |

Details: USECASES_CIVILIAN.md / USECASES_DEFENCE.md. Customer gets ONLY their group's plugins (build_variant.py). Mining customer: only drones with `lidar`+`gas_sensor` tags are composed (fleet.py) + custom AI package (custom_ai.py).
