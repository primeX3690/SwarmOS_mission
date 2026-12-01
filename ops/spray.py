"""
ops/spray.py — precision agricultural spraying: application-rate control, tank budget, field-polygon geofence, drift-aware valve.

Real-world rules implemented (not cosmetic):
  * Flow is NOT a constant: flow_lpm = rate_l_ha * swath * speed * 0.006  -> the dose per hectare stays on target at any ground speed.
  * Valve opens only on a WORKING leg and only if the droplets will LAND inside the owner's field polygon:
    landing point = position + wind * (height / v_fall)  (spray drift), so a downwind border never gets oversprayed.
  * Tank is a finite resource: empty => the drone hands its rows to a relief drone (same path as battery rotation).
  * CoverageMap records the dose actually delivered per 2 m cell -> coverage %, under/over-dosed %, CV, oversprayed m^2 outside the field.
"""
import math
from dataclasses import dataclass


def flow_lpm(rate_l_ha, swath_m, speed_ms):
    return rate_l_ha * swath_m * speed_ms * 60.0 / 10000.0


def drift_offset(wind_xz, height_m, v_fall=3.0):
    """Horizontal displacement of the spray between nozzle and canopy (fall time = height / terminal velocity)."""
    t_fall = max(height_m, 0.0) / max(v_fall, 0.5)
    return (wind_xz[0] * t_fall, wind_xz[1] * t_fall)


def point_in_polygon(p, poly):
    x, z = p
    inside = False
    n = len(poly)
    for i in range(n):
        x1, z1 = poly[i]
        x2, z2 = poly[(i + 1) % n]
        if (z1 > z) != (z2 > z) and x < (x2 - x1) * (z - z1) / (z2 - z1) + x1:
            inside = not inside
    return inside


def polygon_area_m2(poly):
    s = 0.0
    for i in range(len(poly)):
        x1, z1 = poly[i]
        x2, z2 = poly[(i + 1) % len(poly)]
        s += x1 * z2 - x2 * z1
    return abs(s) / 2.0


def plan(polygon, tank_l, rate_l_ha, swath_m, speed_ms, flow_cap_lpm=None, overlap=0.1, runin=12.0):
    """Feasibility plan: litres, tank loads, working time, pump capability and whether the tank can finish the LONGEST row
    (row-level budgeting: a drone never starts a row its tank cannot finish)."""
    from ops import tasks as T
    area_ha = polygon_area_m2(polygon) / 10000.0
    litres = area_ha * rate_l_ha
    need = flow_lpm(rate_l_ha, swath_m * (1 - overlap), speed_ms)
    rows = T.split_polygon(polygon, 10 ** 6, swath_m, overlap=overlap, runin=runin)
    longest = max((sum(math.dist(t.waypoints[k - 1], t.waypoints[k]) for k in range(1, len(t.waypoints)) if t.meta['leg_on'][k]) for t in rows), default=0.0)
    row_l = 1.1 * longest * rate_l_ha * 1e-4 * swath_m * (1 - overlap)
    return {'area_ha': round(area_ha, 3), 'litres_total': round(litres, 2), 'tank_loads': int(math.ceil(litres / tank_l)) if tank_l > 0 else None,
            'flow_lpm_required': round(need, 3), 'pump_ok': flow_cap_lpm is None or need <= flow_cap_lpm,
            'longest_row_litres': round(row_l, 2), 'tank_ok_for_longest_row': tank_l >= row_l,
            'working_minutes': round(area_ha * 10000.0 / max(swath_m * (1 - overlap) * speed_ms, 1e-6) / 60.0, 1)}


def make_spray_mission(polygon, n_drones, tank_l, rate_l_ha, swath=8.0, overlap=0.1, runin=12.0, nozzle_height_m=3.0):
    """Ready-to-upload spraying mission for the ops engine (one row per task so tank budgeting is row-level).
    Spray is clipped to `polygon` (the owner's field) by boom-section control + drift-aware valve."""
    return {'kind': 'polygon_coverage', 'polygon': [list(p) for p in polygon], 'n_strips': 10 ** 6, 'swath': swath, 'overlap': overlap,
            'runin': runin, 'usecase': 'agri_spray', 'n_drones': n_drones,
            'spray': {'tank_l': tank_l, 'rate_l_ha': rate_l_ha, 'nozzle_height_m': nozzle_height_m}}


class CoverageMap:
    """Dose raster (litres per cell) over the field bbox (+margin so oversprayed outside cells are visible)."""

    def __init__(self, polygon, cell=2.0, margin=20.0):
        self.poly, self.cell = [tuple(p) for p in polygon], cell
        xs, zs = [p[0] for p in polygon], [p[1] for p in polygon]
        self.x0, self.z0 = min(xs) - margin, min(zs) - margin
        self.nx = int(math.ceil((max(xs) + margin - self.x0) / cell)) + 1
        self.nz = int(math.ceil((max(zs) + margin - self.z0) / cell)) + 1
        self.dose = {}
        self.inside = {}
        for i in range(self.nx):
            for j in range(self.nz):
                c = self._centre(i, j)
                if point_in_polygon(c, self.poly):
                    self.inside[(i, j)] = True

    def _centre(self, i, j):
        return (self.x0 + (i + 0.5) * self.cell, self.z0 + (j + 0.5) * self.cell)

    def mark(self, centre, heading, swath, length, litres, clip=True):
        """Deposit `litres` over the oriented rectangle swath x length centred at `centre` (heading = unit vector).
        clip=True: boom-section control — only cells inside the field receive spray."""
        hx, hz = heading
        px, pz = -hz, hx
        half_w, half_l = swath / 2.0, max(length, self.cell) / 2.0      # window >= 1 cell along track (litres conserved, smeared by <= 1 cell)
        r = math.hypot(half_w, half_l) + self.cell
        i0, i1 = int((centre[0] - r - self.x0) / self.cell), int((centre[0] + r - self.x0) / self.cell)
        j0, j1 = int((centre[1] - r - self.z0) / self.cell), int((centre[1] + r - self.z0) / self.cell)
        cells = []
        for i in range(max(i0, 0), min(i1, self.nx - 1) + 1):
            for j in range(max(j0, 0), min(j1, self.nz - 1) + 1):
                cx, cz = self._centre(i, j)
                dx, dz = cx - centre[0], cz - centre[1]
                if abs(dx * px + dz * pz) <= half_w and abs(dx * hx + dz * hz) <= half_l and (not clip or (i, j) in self.inside):
                    cells.append((i, j))
        if not cells:
            ci, cj = int((centre[0] - self.x0) / self.cell), int((centre[1] - self.z0) / self.cell)
            if clip and (ci, cj) not in self.inside:
                return
            cells = [(ci, cj)]
        per = litres / len(cells)
        for c in cells:
            self.dose[c] = self.dose.get(c, 0.0) + per

    def report(self, rate_l_ha):
        cell_ha = self.cell * self.cell / 10000.0
        target = rate_l_ha * cell_ha                      # litres per cell at target rate
        ins = list(self.inside)
        doses = [self.dose.get(c, 0.0) for c in ins]
        sprayed = [d for d in doses if d > 0.05 * target]
        mean = sum(doses) / len(doses) if doses else 0.0
        sd = math.sqrt(sum((d - mean) ** 2 for d in doses) / len(doses)) if doses else 0.0
        outside = [c for c, d in self.dose.items() if c not in self.inside and d > 0.05 * target]
        covered = [d for d in doses if d >= 0.5 * target]
        return {'field_ha': round(len(ins) * cell_ha, 3),
                'covered_pct': round(100.0 * len(covered) / max(len(ins), 1), 1),
                'untouched_pct': round(100.0 * (len(doses) - len(sprayed)) / max(len(ins), 1), 1),
                'underdosed_pct': round(100.0 * sum(1 for d in doses if 0.05 * target < d < 0.5 * target) / max(len(ins), 1), 1),
                'overdosed_pct': round(100.0 * sum(1 for d in doses if d > 1.5 * target) / max(len(ins), 1), 1),
                'mean_dose_l_ha': round(mean / cell_ha, 2), 'target_l_ha': rate_l_ha,
                'dose_cv': round(sd / mean, 3) if mean > 0 else None,
                'oversprayed_outside_m2': round(len(outside) * self.cell * self.cell, 1),
                'litres_applied': round(sum(self.dose.values()), 2)}


@dataclass
class Sprayer:
    tank_l: float
    rate_l_ha: float
    swath: float
    nozzle_height_m: float = 3.0
    v_fall: float = 3.0
    applied_l: float = 0.0
    open_s: float = 0.0
    refused_drift_s: float = 0.0          # time the valve stayed shut ONLY because the drifted landing point was outside the field
    pitch: float = 0.0                    # row spacing (flow is metered for THIS width so the field-average dose is on target)
    valve: bool = False
    section_frac: float = 1.0
    refills: int = 0

    @property
    def remaining(self):
        return max(self.tank_l - self.applied_l, 0.0)

    @property
    def empty(self):
        return self.remaining <= 0.02

    def update(self, pos_xz, vel_xz, wind_xz, working_leg, polygon, dt, cov=None):
        """Returns True while the valve is open this tick. Dose follows ground speed (rate control); sections whose drifted
        footprint is outside the field are shut off (boom-section control), the whole valve closes when no section is inside."""
        speed = math.hypot(vel_xz[0], vel_xz[1])
        drift = drift_offset(wind_xz, self.nozzle_height_m, self.v_fall)
        land = (pos_xz[0] + drift[0], pos_xz[1] + drift[1])
        want = working_leg and speed > 0.3 and not self.empty
        frac, hd = 0.0, (1.0, 0.0)
        if speed > 0.3:
            hd = (vel_xz[0] / speed, vel_xz[1] / speed)
            px, pz = -hd[1], hd[0]
            pts = [(land[0] + px * self.swath * f, land[1] + pz * self.swath * f) for f in (-0.4, -0.2, 0.0, 0.2, 0.4)]
            frac = sum(1 for q in pts if point_in_polygon(q, polygon)) / 5.0
        if want and frac == 0.0:
            self.refused_drift_s += dt
        self.valve = bool(want and frac > 0.0)
        self.section_frac = frac
        if self.valve:
            litres = min(flow_lpm(self.rate_l_ha, self.pitch or self.swath, speed) * dt / 60.0 * frac, self.remaining)
            self.applied_l += litres
            self.open_s += dt
            if cov is not None and litres > 0:
                cov.mark(land, hd, self.swath, speed * dt, litres)
        return self.valve
