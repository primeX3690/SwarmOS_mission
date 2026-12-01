"""
profiles.py — Profile (military vs civilian) + build-mode lock   (brief points D, F)
====================================================================================
NAAM-CONFLICT (important): repo mein 'Mode A / Mode B' pehle se *brain* mode hai (A = collective boids, B = individual RL
agent, key 'M'). Tumhare brief mein 'Mode A / Mode B' = Military / Civilian *product profile* hai. Dono alag axes hain,
isliye is axis ko 'PROFILE' kaha gaya (DEFENCE = tumhara Mode A, CIVILIAN = tumhara Mode B). Brain mode untouched.

  profile   | meaning                     | plugins loaded
  ----------+-----------------------------+------------------------------------
  CIVILIAN  | Mode B (civil products)     | plugins/civilian/*   (defence code binary mein hota hi nahi)
  DEFENCE   | Mode A (military products)  | plugins/defence/*
  FULL      | dev / demo (dono)           | dono

Lock: `_build_flags.py` (build_variant.py generate karta hai) maujood ho to BUILD_MODE wahi hai aur env override IGNORE hota hai
(civilian customer build flip nahi kar sakta). Dev tree mein env SWARMOS_BUILD_MODE ya config.BUILD_MODE_DEFAULT chalta hai.
HONEST NOTE: Python mein 'compile-time flag' nahi hota — separation = *files ka build mein na hona* (build_variant.py) + runtime
lock. Real compile-time #ifdef C++ nav core mein hai (cpp/). Binary-level secrecy ke liye Cython/Nuitka build alag step hai.
"""
import os

PROFILES = ('FULL', 'DEFENCE', 'CIVILIAN')
ALIASES = {'A': 'DEFENCE', 'MILITARY': 'DEFENCE', 'DEFENSE': 'DEFENCE', 'B': 'CIVILIAN', 'CIVIL': 'CIVILIAN'}


def _norm(v):
    v = str(v).strip().upper()
    v = ALIASES.get(v, v)
    if v not in PROFILES:
        raise ValueError(f"unknown profile {v!r}; use one of {PROFILES} (aliases {sorted(ALIASES)})")
    return v


def baked_mode():
    try:
        import _build_flags
        return _norm(_build_flags.BUILD_MODE)
    except ImportError:
        return None


def build_mode():
    baked = baked_mode()
    if baked is not None:
        return baked                                   # locked by build_variant.py
    env = os.environ.get('SWARMOS_BUILD_MODE')
    if env:
        return _norm(env)
    from config import BUILD_MODE_DEFAULT
    return _norm(BUILD_MODE_DEFAULT)


def is_locked():
    return baked_mode() is not None


def allowed_groups(profile=None):
    p = _norm(profile) if profile else build_mode()
    return {'FULL': ('civilian', 'defence'), 'CIVILIAN': ('civilian',), 'DEFENCE': ('defence',)}[p]


def baked_sectors():
    try:
        import _build_flags
        s = getattr(_build_flags, 'SECTORS', None)
        return tuple(s) if s else None
    except ImportError:
        return None


def allowed_sectors():
    """None = every sector of the allowed groups. Locked builds: _build_flags.SECTORS. Dev tree: env SWARMOS_SECTORS=a,b."""
    if baked_mode() is not None:
        return baked_sectors()                          # locked build ignores the env override
    env = os.environ.get('SWARMOS_SECTORS')
    return tuple(x.strip() for x in env.split(',') if x.strip()) if env else None


def label(profile=None):
    p = _norm(profile) if profile else build_mode()
    return {'FULL': 'FULL (dev)', 'DEFENCE': 'Defence (Mode A)', 'CIVILIAN': 'Civilian (Mode B)'}[p]
