"""
hw/thermal.py — thermal-imaging survivor search: frame simulator + detector + pixel->ground->GPS projection.

Detector (numpy only, runs on a Jetson/CPU): adaptive threshold (median + k*MAD of the frame, floored at min_dT) -> 4-connected blobs ->
physical size gate in metres (a person lying/standing is ~0.1-1.5 m^2 seen from above; rocks/vehicles/sun patches are bigger) ->
2-frame persistence (noise does not repeat at the same ground point) -> ground offset = (pixel - centre) x GSD rotated by heading.
`engine_detector(eng)` plugs it into the ops engine: a thermal-kind anomaly counts as FOUND only when this detector finds it.
Honest scope: frames are simulated (ambient + NETD noise + scene clutter + decoys); on hardware feed real radiometric frames to detect().
"""
import math
from collections import deque

import numpy as np

THERMAL_KINDS = {'survivor', 'heat_signature'}


class ThermalCamera:
    """Nadir-looking LWIR sensor model. GSD = footprint / width_px; footprint = 2 h tan(FOV/2)."""

    def __init__(self, width=96, height=72, fov_deg=40.0, netd_k=0.08, ambient_c=18.0):
        self.w, self.h, self.fov, self.netd, self.amb = width, height, fov_deg, netd_k, ambient_c

    def gsd(self, alt_m):
        return 2.0 * alt_m * math.tan(math.radians(self.fov) / 2.0) / self.w

    def render(self, pos_xz, alt_m, heading, objects, rng):
        """objects: [{'pos':(x,z), 'dT':K above ground, 'size_m': (len, wid)}] -> frame in deg C."""
        g = self.gsd(alt_m)
        jj, ii = np.mgrid[0:self.h, 0:self.w]
        cx, cy = (self.w - 1) / 2.0, (self.h - 1) / 2.0
        u, v = (ii - cx) * g, (jj - cy) * g                      # metres right / forward in the camera frame
        ch, sh = math.cos(heading), math.sin(heading)
        gx = pos_xz[0] + u * ch + v * sh                         # camera frame -> world (x East, z North)
        gz = pos_xz[1] - u * sh + v * ch
        clutter = rng.normal(0.0, 0.05, (self.h // 8 + 2, self.w // 8 + 2)).repeat(8, 0).repeat(8, 1)[:self.h, :self.w] * 8.0   # slow scene gradients
        frame = self.amb + clutter + rng.normal(0.0, self.netd, (self.h, self.w))
        for o in objects:
            ln, wd = o.get('size_m', (0.5, 0.5))
            m = (np.abs(gx - o['pos'][0]) <= ln / 2.0) & (np.abs(gz - o['pos'][1]) <= wd / 2.0)
            frame[m] += o['dT']
        return frame


def _blobs(mask):
    h, w = mask.shape
    seen = np.zeros_like(mask, dtype=bool)
    out = []
    for y, x in zip(*np.nonzero(mask)):
        if seen[y, x]:
            continue
        q, pix = deque([(y, x)]), []
        seen[y, x] = True
        while q:
            cy, cx = q.popleft()
            pix.append((cy, cx))
            for ny, nx in ((cy + 1, cx), (cy - 1, cx), (cy, cx + 1), (cy, cx - 1)):
                if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not seen[ny, nx]:
                    seen[ny, nx] = True
                    q.append((ny, nx))
        out.append(pix)
    return out


def detect(frame, gsd, min_dT=3.0, k_mad=6.0, area_m2=(0.08, 1.8), max_aspect=4.0):
    """-> [{'u','v' (m from nadir), 'dT','area_m2','conf'}] for blobs that look like a person-sized heat source."""
    med = float(np.median(frame))
    mad = float(np.median(np.abs(frame - med))) * 1.4826 + 1e-6
    thr = med + max(min_dT, k_mad * mad)
    dets = []
    for pix in _blobs(frame > thr):
        a = len(pix) * gsd * gsd
        ys, xs = [p[0] for p in pix], [p[1] for p in pix]
        hh, ww = (max(ys) - min(ys) + 1), (max(xs) - min(xs) + 1)
        if not (area_m2[0] <= a <= area_m2[1]) or max(hh, ww) / max(min(hh, ww), 1) > max_aspect:
            continue
        dT = float(np.mean([frame[y, x] for y, x in pix]) - med)
        cy, cx = float(np.mean(ys)), float(np.mean(xs))
        dets.append({'cy': cy, 'cx': cx, 'dT': dT, 'area_m2': a, 'conf': min(1.0, (dT / 8.0) * min(len(pix) / 4.0, 1.0))})
    return dets


def pixel_to_world(det, cam, pos_xz, alt_m, heading):
    g = cam.gsd(alt_m)
    u, v = (det['cx'] - (cam.w - 1) / 2.0) * g, (det['cy'] - (cam.h - 1) / 2.0) * g
    ch, sh = math.cos(heading), math.sin(heading)
    return (pos_xz[0] + u * ch + v * sh, pos_xz[1] - u * sh + v * ch)


def engine_detector(eng, camera=None, persist=2, match_m=2.0, decoys=None, seed=0):
    """Install as `eng.detector = engine_detector(eng)`. Thermal-kind anomalies need `persist` consecutive confirming frames from the same
    drone; other kinds pass through. `decoys`: [{'pos','dT','size_m'}] hot non-targets (rocks, engines) used to test false-alarm rejection."""
    cam = camera or ThermalCamera()
    rng = np.random.default_rng(seed)
    streak, state = {}, {'frames': 0, 'false_alarms': 0, 'hits': 0}
    decoys = decoys if decoys is not None else getattr(eng, 'world_decoys', [])

    def _det(agent, an):
        if an['kind'] not in THERMAL_KINDS:
            return True
        d = agent.d
        alt = max(d.position.y, 5.0)
        hd = math.atan2(d.velocity.x, d.velocity.z) if (d.velocity.x or d.velocity.z) else 0.0
        objs = [{'pos': an['pos'], 'dT': an.get('dT', 7.0), 'size_m': an.get('size_m', (0.6, 0.5))}] + [o for o in decoys if math.dist(o['pos'], (d.position.x, d.position.z)) < 40]
        frame = cam.render((d.position.x, d.position.z), alt, hd, objs, rng)
        state['frames'] += 1
        ok = False
        for dt_ in detect(frame, cam.gsd(alt)):
            w = pixel_to_world(dt_, cam, (d.position.x, d.position.z), alt, hd)
            if math.dist(w, an['pos']) <= match_m:
                ok = True
            elif math.dist(w, an['pos']) > match_m:
                state['false_alarms'] += 1
        key = (agent.id, an['id'])
        streak[key] = streak.get(key, 0) + 1 if ok else 0
        if streak[key] >= persist:
            state['hits'] += 1
            return True
        return False
    _det.stats = state
    return _det
