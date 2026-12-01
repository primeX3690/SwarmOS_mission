"""
hw/airframe_profile.py — hardware-agnostic scaling: ONE software stack, any airframe from a 0.25 kg nano to 25 kg+ heavy-lift / VTOL.

Given an airframe (endurance.CATALOG key or your own endurance.Airframe) + payload + camera + radio, derive the numbers that must
change with size, from first principles instead of hand-tuning:
  cruise speed   : best-endurance speed from the power curve (capped at 80% of v_max)
  separation     : max(4 m, 4 x airframe span + 2 m)   -> a 55 kg octo keeps ~14 m, a nano 4 m
  waypoint tol.  : max(1 m, 0.4 s x speed)            -> big/fast machines cannot hit a 1 m gate
  swath          : 2 x altitude x tan(FOV/2) x (1 - sensor margin)
  radio range    : by link class (wifi / fhss900 / lora)
  battery drain  : endurance.BatteryDrain (real %/s at speed + payload)
  flight limits  : MAVSDK FlightBridge Limits (speed, geofence, reserve %) scaled to the airframe
"""
import math

import endurance as E
from ops.engine import OpsConfig

RADIO_RANGE_M = {'wifi': 300.0, 'fhss900': 2000.0, 'lora': 5000.0, 'mesh_radio_5km': 5000.0}


def span_m(f):
    """Characteristic size (m): multirotor ~ 1.3 x equivalent rotor-disc diameter, fixed wing = sqrt(area x aspect)."""
    if f.kind == 'fixedwing':
        return math.sqrt(f.wing_area * f.aspect)
    return 1.3 * 2.0 * math.sqrt(max(f.disk_area, 1e-6) / math.pi)


def resolve(frame):
    return E.CATALOG[frame] if isinstance(frame, str) else frame


def derive(frame, payload_kg=0.0, altitude_m=40.0, fov_deg=60.0, radio='wifi', sensor_margin=0.1, comm_range_m=None):
    f = resolve(frame)
    perf = E.performance(f, payload_kg=payload_kg, alt_m=0.0)
    speed = min(perf['v_best_endurance'], 0.8 * f.v_max)
    span = span_m(f)
    swath = 2.0 * altitude_m * math.tan(math.radians(fov_deg) / 2.0) * (1.0 - sensor_margin)
    return {'airframe': f.name, 'payload_kg': payload_kg, 'lift_ok': perf['lift_ok'], 'endurance_min': round(perf['max_endurance_min'], 1),
            'range_km': round(perf['max_range_km'], 1), 'speed_ms': round(speed, 1), 'span_m': round(span, 2),
            'sep_radius_m': round(max(4.0, 4.0 * span + 2.0), 1), 'wp_tol_m': round(max(1.0, 0.4 * speed), 1), 'swath_m': round(swath, 1),
            'comm_range_m': comm_range_m or RADIO_RANGE_M[radio], 'altitude_m': altitude_m}


def ops_config_for(frame, payload_kg=0.0, altitude_m=40.0, fov_deg=60.0, radio='wifi', **kw):
    d = derive(frame, payload_kg, altitude_m, fov_deg, radio)
    return OpsConfig(comm_range=d['comm_range_m'], speed=d['speed_ms'], swath=d['swath_m'], wp_tol=d['wp_tol_m'], sep_radius=d['sep_radius_m'],
                     detect_range=max(2.0, 0.1 * altitude_m), standoff=max(25.0, 4.0 * d['span_m']), **kw)


def flight_limits_for(frame, payload_kg=0.0, altitude_m=40.0, geofence_radius_m=500.0):
    """kwargs for hw.mavsdk_bridge.Limits (heavy machines: slower vertical rate, bigger energy reserve)."""
    f = resolve(frame)
    d = derive(f, payload_kg, altitude_m)
    heavy = f.mass_empty + payload_kg >= 20.0
    return {'geofence_radius_m': geofence_radius_m, 'min_alt_m': 2.0 if span_m(f) < 1.0 else 5.0, 'max_alt_m': max(120.0, altitude_m + 30.0),
            'max_hspeed': round(min(f.v_max, 1.25 * d['speed_ms']), 1), 'max_vspeed': 1.5 if heavy else 2.5,
            'hold_after_s': 0.6, 'rtl_after_s': 5.0, 'rth_pct': 30.0 if heavy else 25.0, 'land_pct': 15.0 if heavy else 12.0}


def catalog_table(altitude_m=40.0):
    rows = []
    for k, f in E.CATALOG.items():
        for pl in (0.0, round(0.5 * f.payload_max, 2), f.payload_max):
            d = derive(k, pl, altitude_m)
            rows.append({'frame': k, **d})
    return rows
