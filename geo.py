"""geo.py — local metric frame <-> WGS-84 latitude/longitude (for the 'exact GPS location' in alerts and reports).

Frame convention used everywhere in SwarmOS: x = East (m), z = North (m). LocalFrame(lat0, lon0) is the home/base point.
Uses the WGS-84 ellipsoid radii of curvature (error < 0.1% inside ~10 km, far below GNSS noise); no external deps.
"""
import math

_A = 6378137.0                 # WGS-84 semi-major axis (m)
_E2 = 6.69437999014e-3         # first eccentricity squared


class LocalFrame:
    def __init__(self, lat0, lon0):
        if not (-90.0 <= lat0 <= 90.0 and -180.0 <= lon0 <= 180.0):
            raise ValueError("lat/lon out of range")
        self.lat0, self.lon0 = float(lat0), float(lon0)
        s = math.sin(math.radians(lat0))
        w = math.sqrt(1.0 - _E2 * s * s)
        self._m_per_deg_lat = math.radians(1.0) * _A * (1.0 - _E2) / (w ** 3)     # meridian radius of curvature
        self._m_per_deg_lon = math.radians(1.0) * _A * math.cos(math.radians(lat0)) / w   # prime-vertical radius * cos(lat)

    def to_latlon(self, x, z):
        return (self.lat0 + z / self._m_per_deg_lat, self.lon0 + x / self._m_per_deg_lon)

    def to_local(self, lat, lon):
        return ((lon - self.lon0) * self._m_per_deg_lon, (lat - self.lat0) * self._m_per_deg_lat)


def haversine_m(lat1, lon1, lat2, lon2):
    r = 6371008.8
    p1, p2 = math.radians(lat1), math.radians(lat2)
    a = math.sin((p2 - p1) / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(math.radians(lon2 - lon1) / 2) ** 2
    return 2 * r * math.asin(math.sqrt(a))
