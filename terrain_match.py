"""
terrain_match.py — TERCOM-style terrain-profile matching (periodic ABSOLUTE fix without GNSS)
==============================================================================================
Concept (brief point H, 'Map/scene matching'): drone ke paas pre-loaded terrain map (DEM) hai. Flight mein har
TERCOM_STEP_M meter pe terrain height naapta hai (terrain = baro altitude - radar altitude, noise
TERCOM_ALT_SIGMA). Last TERCOM_SAMPLES measurements ka *profile* map pe correlate hota hai: believed track ko
candidate offsets (dx, dz) se shift karke MSE minimise karo. Best offset = drift ka estimate -> Navigator ko
position fix. Isse dead-reckoning drift badhta nahi, har ~300 m pe reset hota hai (bounded error).

Honest limits: flat terrain (roughness < TERCOM_MIN_ROUGHNESS) pe fix nahi lagta (ambiguous); map ki resolution aur
radar-altimeter noise accuracy ki floor hain; synthetic DEM yahan simulation ke liye hai — real mission mein DEM
(SRTM / survey) load karo (`TerrainMap.from_grid`).
"""
import math
import random
import numpy as np

from config import TERCOM_STEP_M, TERCOM_SAMPLES, TERCOM_ALT_SIGMA, TERCOM_MIN_ROUGHNESS


class TerrainMap:
    def __init__(self, seed=1, amp=25.0, wavelength=220.0, n_waves=7):
        rng = random.Random(seed)
        self.waves = [(rng.uniform(0.4, 1.0) * amp / n_waves * 2.2,
                       2 * math.pi / (wavelength * rng.uniform(0.5, 1.6)),
                       rng.uniform(0, 2 * math.pi), rng.uniform(0, 2 * math.pi),
                       rng.uniform(0, 2 * math.pi)) for _ in range(n_waves)]
        self._grid = None

    @classmethod
    def from_grid(cls, heights, x0, z0, cell):
        """Real DEM: heights[iz][ix] metres, origin (x0,z0), cell size (m). Bilinear lookup."""
        m = cls.__new__(cls)
        m.waves = []
        m._grid = (np.asarray(heights, dtype=float), x0, z0, cell)
        return m

    def height(self, x, z):
        x = np.asarray(x, dtype=float)
        z = np.asarray(z, dtype=float)
        if self._grid is not None:
            g, x0, z0, c = self._grid
            fx, fz = (x - x0) / c, (z - z0) / c
            ix = np.clip(np.floor(fx).astype(int), 0, g.shape[1] - 2)
            iz = np.clip(np.floor(fz).astype(int), 0, g.shape[0] - 2)
            ax, az = np.clip(fx - ix, 0, 1), np.clip(fz - iz, 0, 1)
            return (g[iz, ix] * (1 - ax) * (1 - az) + g[iz, ix + 1] * ax * (1 - az)
                    + g[iz + 1, ix] * (1 - ax) * az + g[iz + 1, ix + 1] * ax * az)
        h = np.zeros_like(x + z)
        for a, k, px, pz, ph in self.waves:
            h = h + a * np.sin(k * x + px) * np.cos(k * 0.8 * z + pz + ph)
        return h


class MapMatcher:
    """Per-drone matcher. step(true_pos, belief_pos, nav, dt): har frame call karo."""
    def __init__(self, terrain, search_radius=60.0, grid_step=4.0, step_m=TERCOM_STEP_M,
                 n_samples=TERCOM_SAMPLES, alt_sigma=TERCOM_ALT_SIGMA, min_rough=TERCOM_MIN_ROUGHNESS):
        self.terrain = terrain
        self.R, self.gs = search_radius, grid_step
        self.step_m, self.n, self.alt_sigma, self.min_rough = step_m, n_samples, alt_sigma, min_rough
        self.samples = []            # (belief_x, belief_z, measured_terrain)
        self._last = None            # true position at last sample
        self.fixes = 0
        self.skipped = 0
        self.last_offset = None
        g = np.arange(-self.R, self.R + 1e-9, self.gs)
        self._dx, self._dz = np.meshgrid(g, g)
        self.last_apply_samples = 0

    def _sample(self, true_x, true_z, bel_x, bel_z):
        meas = float(self.terrain.height(true_x, true_z)) + random.gauss(0, self.alt_sigma)
        self.samples.append((bel_x, bel_z, meas))
        if len(self.samples) > self.n:
            self.samples.pop(0)

    def match(self):
        """(offset_x, offset_z, quality) ya None. offset = (true - belief) estimate."""
        if len(self.samples) < self.n:
            return None
        bx = np.array([s[0] for s in self.samples])
        bz = np.array([s[1] for s in self.samples])
        zm = np.array([s[2] for s in self.samples])
        if zm.std() < self.min_rough:
            self.skipped += 1
            return None
        cost = np.zeros_like(self._dx)
        for i in range(self.n):
            cost += (self.terrain.height(bx[i] + self._dx, bz[i] + self._dz) - zm[i]) ** 2
        cost /= self.n
        k = np.unravel_index(np.argmin(cost), cost.shape)
        best = cost[k]
        # ambiguity: best cost away from the optimum's neighbourhood vs optimum
        mask = (np.hypot(self._dx - self._dx[k], self._dz - self._dz[k]) > 3 * self.gs)
        second = cost[mask].min() if mask.any() else best * 10
        quality = best / max(second, 1e-9)           # small = unambiguous
        if best > (3.0 * self.alt_sigma) ** 2 or quality > 0.55:
            self.skipped += 1
            return None
        return float(self._dx[k]), float(self._dz[k]), quality

    def step(self, true_pos, belief_pos, nav):
        if self._last is None:
            self._last = (true_pos.x, true_pos.z)
            return False
        if math.hypot(true_pos.x - self._last[0], true_pos.z - self._last[1]) < self.step_m:
            return False
        self._last = (true_pos.x, true_pos.z)
        self._sample(true_pos.x, true_pos.z, belief_pos.x, belief_pos.z)
        r = self.match()
        if r is None:
            return False
        ox, oz, q = r
        # fix = current belief + estimated offset; sigma ~ grid resolution + alt noise
        sig = max(self.gs * 0.7, 2.5)
        nav.position_fix(nav.x + ox, nav.z + oz, sig)
        nav.anchor_age = 0.0
        # samples were taken in the OLD belief frame — shift them so the next profile is consistent
        self.samples = [(s[0] + ox, s[1] + oz, s[2]) for s in self.samples]
        self.fixes += 1
        self.last_offset = (ox, oz)
        return True
