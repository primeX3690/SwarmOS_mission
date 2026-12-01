"""
endurance.py — endurance / range / payload / speed / altitude capability model  (brief point I)
=================================================================================================
First-principles energy model (no black-box fudge):

 Multirotor : momentum theory. Level flight induced velocity vi solves  vi = vh^2 / sqrt(v^2 + vi^2)
              (vh = hover induced velocity), P_induced = T*vi/FM_eff, profile power ~ (1+3*mu^2), parasite
              0.5*rho*CdA*v^3. Electrical = mechanical/eta + avionics + payload power.
 Fixed-wing : P = 0.5*rho*S*CD0*v^3 + 2*(mg)^2/(rho*v*S*pi*e*AR)  -> real best-endurance / best-range speeds.
 Battery    : usable = Wh * DoD * temperature factor * (1 - k*C-rate)  (high discharge rate loses capacity).
 Air        : ISA density with altitude and temperature offset (density altitude).
 Wind       : endurance depends on airspeed only; range uses ground speed (headwind / tailwind / round-trip).

Outputs feed ops/ (battery-drain per second at current speed+payload, sortie planning) and docs/ENDURANCE.md.
Airframe numbers are TYPICAL class values, not a specific product — replace with your airframe's datasheet via
`Airframe(...)`; the model then re-derives everything.
"""
import math
from dataclasses import dataclass, replace

G = 9.80665


@dataclass(frozen=True)
class Airframe:
    name: str
    kind: str                 # 'multirotor' | 'fixedwing'
    mass_empty: float         # kg, incl. battery
    battery_wh: float
    payload_max: float        # kg
    v_max: float              # m/s airspeed
    disk_area: float = 0.0    # m^2 total rotor disk (multirotor)
    fm: float = 0.62          # rotor figure of merit
    eta: float = 0.75         # battery->shaft efficiency (ESC+motor+prop)
    cda: float = 0.02         # m^2 parasite drag area (multirotor, at ~0 pitch)
    utip: float = 110.0       # m/s
    wing_area: float = 0.0    # fixed-wing
    cd0: float = 0.03
    aspect: float = 9.0
    oswald: float = 0.8
    avionics_w: float = 10.0
    dod: float = 0.8          # usable depth of discharge
    reserve: float = 0.2      # mission reserve fraction of usable energy (RTH / landing margin)
    c_rate_loss: float = 0.04


CATALOG = {
    'nano':        Airframe('nano (indoor / mesh relay)',      'multirotor', 0.25, 12,   0.05, 12, disk_area=0.0133, fm=0.50, eta=0.65, cda=0.004, avionics_w=2.0),
    'small_quad':  Airframe('small quad (agri / inspection)',  'multirotor', 1.6,  78,   0.8,  18, disk_area=0.196,  fm=0.60, eta=0.72, cda=0.015, avionics_w=8.0),
    'medium_hex':  Airframe('medium hex (survey / LiDAR / mining)', 'multirotor', 6.0, 300, 3.0, 20, disk_area=0.754, fm=0.65, eta=0.75, cda=0.04, avionics_w=20.0),
    'heavy_lift':  Airframe('heavy-lift (50 kg payload class)', 'multirotor', 55.0, 6000, 50.0, 18, disk_area=4.02,  fm=0.68, eta=0.78, cda=0.30, avionics_w=60.0),
    'vtol_wing':   Airframe('fixed-wing VTOL (rail / grid corridor)', 'fixedwing', 4.0, 220, 1.0, 30, wing_area=0.55, cd0=0.032, aspect=10, oswald=0.8, eta=0.70, avionics_w=12.0, disk_area=0.0),
}


# ---------------------------------------------------------------------------
# Atmosphere + battery
# ---------------------------------------------------------------------------
def air_density(alt_m=0.0, delta_t_c=0.0):
    """ISA density at altitude with temperature offset (hot day => high density-altitude => less lift/thrust)."""
    p = 101325.0 * (1 - 2.25577e-5 * alt_m) ** 5.25588
    t = 288.15 - 0.0065 * alt_m + delta_t_c
    return p / (287.05 * t)


def temp_capacity_factor(ambient_c):
    return 1.0 if ambient_c >= 15 else max(0.6, 1.0 - 0.012 * (15 - ambient_c))


def usable_energy_wh(f, power_w, ambient_c=25.0):
    c_rate = power_w / max(f.battery_wh, 1e-9)
    return f.battery_wh * f.dod * temp_capacity_factor(ambient_c) * max(0.6, 1 - f.c_rate_loss * c_rate)


# ---------------------------------------------------------------------------
# Power models
# ---------------------------------------------------------------------------
def _multirotor_power(f, mass, v, rho, payload_w=0.0):
    T = mass * G
    vh = math.sqrt(T / (2 * rho * f.disk_area))
    vi = vh
    for _ in range(60):                                        # fixed-point: vi = vh^2/sqrt(v^2+vi^2)
        vi_new = vh * vh / math.sqrt(v * v + vi * vi)
        if abs(vi_new - vi) < 1e-9:
            break
        vi = 0.5 * vi + 0.5 * vi_new
    p_ind = T * vi / f.fm * 0.75                               # induced share of hover power (rest = profile)
    p_hover_profile = T * vh / f.fm * 0.25
    mu = v / f.utip
    p_prof = p_hover_profile * (1 + 3 * mu * mu)
    p_par = 0.5 * rho * f.cda * v ** 3
    return (p_ind + p_prof + p_par) / f.eta + f.avionics_w + payload_w


def _fixedwing_power(f, mass, v, rho, payload_w=0.0):
    v = max(v, 1.0)
    q = 0.5 * rho * v * v
    cl = mass * G / (q * f.wing_area)
    cd = f.cd0 + cl * cl / (math.pi * f.oswald * f.aspect)
    return (q * f.wing_area * cd * v) / f.eta + f.avionics_w + payload_w


def power_w(f, v=0.0, payload_kg=0.0, alt_m=0.0, delta_t_c=0.0, payload_w=0.0):
    """Electrical power (W) at airspeed v. Fixed-wing at v < stall is not flyable (VTOL hover uses a rotor model)."""
    payload_kg = min(payload_kg, f.payload_max)
    mass = f.mass_empty + payload_kg
    rho = air_density(alt_m, delta_t_c)
    if f.kind == 'fixedwing':
        return _fixedwing_power(f, mass, v, rho, payload_w)
    return _multirotor_power(f, mass, v, rho, payload_w)


def max_thrust_ok(f, payload_kg, alt_m=0.0, delta_t_c=0.0, twr=1.8):
    """Basic lift feasibility: can the rotors give twr x weight at this density altitude? (heuristic)"""
    if f.kind == 'fixedwing':
        return True
    rho = air_density(alt_m, delta_t_c)
    rated = twr * (f.mass_empty + f.payload_max) * G * (rho / 1.225)       # thrust scales ~rho
    return rated >= 1.15 * (f.mass_empty + payload_kg) * G


# ---------------------------------------------------------------------------
# Performance envelope
# ---------------------------------------------------------------------------
def performance(f, payload_kg=0.0, alt_m=0.0, delta_t_c=0.0, ambient_c=25.0, wind_ms=0.0, payload_w=0.0):
    """Dict: hover endurance, best endurance (+speed), best range (+speed), round-trip range in wind, usable energy.
    All times are mission-usable (after reserve)."""
    payload_kg = min(payload_kg, f.payload_max)
    vmin = 0.0 if f.kind == 'multirotor' else 12.0 if f.name.startswith('fixed') or f.wing_area else 12.0
    if f.kind == 'fixedwing':                                  # stall margin from CLmax=1.3
        rho = air_density(alt_m, delta_t_c)
        vmin = 1.15 * math.sqrt(2 * (f.mass_empty + payload_kg) * G / (rho * f.wing_area * 1.3))
    speeds = [vmin + i * (f.v_max - vmin) / 160 for i in range(161)]
    best_e = (0.0, None)
    best_r = (0.0, None)
    for v in speeds:
        p = power_w(f, v, payload_kg, alt_m, delta_t_c, payload_w)
        e = usable_energy_wh(f, p, ambient_c) * (1 - f.reserve)
        t_h = e / p
        if t_h > best_e[0]:
            best_e = (t_h, v)
        gs = v - wind_ms if wind_ms > 0 else v + (-wind_ms)
        if gs > 0.5:
            rng_km = gs * t_h * 3.6
            if rng_km > best_r[0]:
                best_r = (rng_km, v)
    hover = None
    if f.kind == 'multirotor':
        ph = power_w(f, 0.0, payload_kg, alt_m, delta_t_c, payload_w)
        hover = usable_energy_wh(f, ph, ambient_c) * (1 - f.reserve) / ph * 60.0
    # round trip (out into wind w, back with wind) at the best-range airspeed
    v_br = best_r[1]
    rt = None
    if v_br:
        w = abs(wind_ms)
        out_gs, back_gs = max(v_br - w, 0.1), v_br + w
        p = power_w(f, v_br, payload_kg, alt_m, delta_t_c, payload_w)
        t_total = usable_energy_wh(f, p, ambient_c) * (1 - f.reserve) / p * 3600.0
        # distance d out and back: d/out_gs + d/back_gs = t_total
        d = t_total / (1 / out_gs + 1 / back_gs)
        rt = d / 1000.0
    return {
        'airframe': f.name, 'payload_kg': payload_kg, 'alt_m': alt_m, 'delta_t_c': delta_t_c, 'wind_ms': wind_ms,
        'hover_min': hover,
        'max_endurance_min': best_e[0] * 60.0, 'v_best_endurance': best_e[1],
        'max_range_km': best_r[0], 'v_best_range': best_r[1],
        'round_trip_radius_km': rt,
        'lift_ok': max_thrust_ok(f, payload_kg, alt_m, delta_t_c),
        'power_hover_w': power_w(f, vmin if f.kind == 'fixedwing' else 0.0, payload_kg, alt_m, delta_t_c, payload_w),
    }


def payload_sweep(f, steps=5, **kw):
    return [performance(f, f.payload_max * i / steps, **kw) for i in range(steps + 1)]


def plan_sorties(f, track_km, speed_ms, payload_kg=0.0, wind_ms=0.0, turnaround_min=8.0, **kw):
    """Corridor / area track of `track_km` at `speed_ms` airspeed: sorties needed, drone-hours, wall-time.
    Each sortie = usable energy window; battery swap/recharge = turnaround_min."""
    p = power_w(f, speed_ms, payload_kg, kw.get('alt_m', 0.0), kw.get('delta_t_c', 0.0))
    t_sortie = usable_energy_wh(f, p, kw.get('ambient_c', 25.0)) * (1 - f.reserve) / p * 3600.0
    gs = max(speed_ms - abs(wind_ms) * 0.5, 0.5)               # average over mixed headings
    dist_per_sortie_km = gs * t_sortie / 1000.0
    n = math.ceil(track_km / max(dist_per_sortie_km, 1e-6))
    return {'sorties': n, 'sortie_min': t_sortie / 60.0, 'km_per_sortie': dist_per_sortie_km,
            'total_flight_h': track_km / (gs * 3.6), 'turnaround_min': turnaround_min}


def swarm_capability(f, n_drones, area_km2, swath_m, speed_ms, payload_kg=0.0, deadline_min=None, **kw):
    """Area coverage with n_drones (lawnmower, swath width): can it finish before the deadline incl. battery swaps?"""
    track_km = area_km2 * 1e6 / swath_m / 1000.0
    per_drone_km = track_km / n_drones
    s = plan_sorties(f, per_drone_km, speed_ms, payload_kg, **kw)
    wall_min = s['total_flight_h'] * 60 + max(0, s['sorties'] - 1) * s['turnaround_min']
    return {'track_km': track_km, 'per_drone_km': per_drone_km, **s, 'wall_min': wall_min,
            'meets_deadline': None if deadline_min is None else wall_min <= deadline_min}


class BatteryDrain:
    """Sim hook: % battery per second at current speed/payload (ops engine uses it instead of fixed 0.8 %/s)."""
    def __init__(self, f, payload_kg=0.0, alt_m=0.0, time_scale=1.0):
        self.f, self.payload, self.alt, self.k = f, payload_kg, alt_m, time_scale

    def pct_per_s(self, speed_ms):
        p = power_w(self.f, speed_ms, self.payload, self.alt)
        return 100.0 * p / (self.f.battery_wh * 3600.0 * self.f.dod) * self.k


if __name__ == '__main__':
    for key, f in CATALOG.items():
        r = performance(f, payload_kg=f.payload_max * 0.5)
        print(f"{key:11s} hover={r['hover_min']} max_end={r['max_endurance_min']:.1f}min@{r['v_best_endurance']:.1f}m/s "
              f"range={r['max_range_km']:.1f}km@{r['v_best_range']:.1f}m/s")
