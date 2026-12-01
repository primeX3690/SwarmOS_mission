"""
fleet.py — fleet composition by capability  (brief point G: 'mining wale ko sirf mining-capable drones')
=======================================================================================================
Har drone ke paas capability TAGS hote hain (payload/sensors). Customer ke use-case plugin ki `requires` tags se fleet banti hai:
sirf matching drones customer ko jaate/assign hote hain. Missing capability report hoti hai (kitne aur chahiye)."""
from dataclasses import dataclass, field

import plugins


@dataclass
class DroneSpec:
    drone_id: str
    frame: str                      # endurance.CATALOG key
    tags: frozenset = field(default_factory=frozenset)
    customer: str = ''


def compose(plugin_id, inventory, n_needed, profile=None, reserve=1):
    """inventory: [DroneSpec]. Returns {'selected': [...], 'reserves': [...], 'missing': int, 'rejected': {id: reason}}"""
    spec = plugins.get(plugin_id, profile)
    need = set(spec.requires)
    ok, rejected = [], {}
    for d in inventory:
        miss = need - set(d.tags)
        if miss:
            rejected[d.drone_id] = f"missing {sorted(miss)}"
        elif d.frame not in spec.frames and spec.frames:
            rejected[d.drone_id] = f"airframe {d.frame} not in {list(spec.frames)}"
        else:
            ok.append(d)
    opt = set(spec.optional)
    ok.sort(key=lambda d: -len(opt & set(d.tags)))               # prefer drones with optional extras (e.g. rtk)
    sel = ok[:n_needed]
    res = ok[n_needed:n_needed + reserve]
    return {'selected': sel, 'reserves': res, 'missing': max(0, n_needed + reserve - len(ok)), 'rejected': rejected,
            'plugin': plugin_id}
