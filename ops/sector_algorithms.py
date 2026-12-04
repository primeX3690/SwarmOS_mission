"""Reusable sector planning and action-label helpers (no plugin imports at module load)."""

import importlib
import math

import profiles


def _plugin_spec(group, sector, plugin_id=None):
    if group not in profiles.allowed_groups(profiles.build_mode()):
        raise PermissionError(f'{group} actions are not enabled in {profiles.build_mode()} mode')
    import plugins

    specs = [
        spec for spec in plugins.discover().values()
        if spec.group == group and spec.sector == sector and
        (plugin_id is None or spec.id == plugin_id)
    ]
    if not specs:
        return None
    return sorted(specs, key=lambda spec: spec.id)[0]


def action_labels(group, sector, plugin_id=None):
    spec = _plugin_spec(group, sector, plugin_id)
    if spec is None:
        raise ValueError(f'no {group} plugin is available for sector {sector!r}')
    labels = spec.extra.get('actions')
    if not isinstance(labels, (tuple, list)) or len(labels) != 3:
        raise ValueError(f'plugin {spec.id} must define three actions')
    return tuple(labels)


def voronoi_cells(sites, bounds):
    """Clip an axis-aligned survey area into deterministic, non-overlapping Voronoi cells."""
    x0, z0, x1, z1 = map(float, bounds)
    if not (x0 < x1 and z0 < z1):
        raise ValueError('bounds must have positive width and height')
    points = [(float(p[0]), float(p[1])) for p in sites]
    if len(set(points)) != len(points):
        raise ValueError('Voronoi sites must be unique')
    cells = []
    for i, site in enumerate(points):
        polygon = [(x0, z0), (x1, z0), (x1, z1), (x0, z1)]
        for j, other in enumerate(points):
            if i == j:
                continue
            # Keep points closer to site than other: a*x + b*z <= c.
            a, b = 2.0 * (other[0] - site[0]), 2.0 * (other[1] - site[1])
            c = other[0] ** 2 + other[1] ** 2 - site[0] ** 2 - site[1] ** 2
            clipped = []
            if not polygon:
                break
            for start, end in zip(polygon, polygon[1:] + polygon[:1]):
                fs = a * start[0] + b * start[1] - c
                fe = a * end[0] + b * end[1] - c
                inside_start, inside_end = fs <= 1e-9, fe <= 1e-9
                if inside_start:
                    clipped.append(start)
                if inside_start != inside_end:
                    t = fs / (fs - fe)
                    clipped.append((start[0] + t * (end[0] - start[0]),
                                    start[1] + t * (end[1] - start[1])))
            polygon = clipped
        cells.append(tuple(polygon))
    return tuple(cells)


def multi_angle_plan(center, radius, angles=4):
    if radius <= 0 or angles < 2:
        raise ValueError('radius must be positive and angles must be at least two')
    cx, cz = map(float, center)
    return tuple((cx + radius * math.cos(2 * math.pi * i / angles),
                  cz + radius * math.sin(2 * math.pi * i / angles))
                 for i in range(angles))


def battery_relay_pairs(drones, threshold=25.0, reserve_min=60.0):
    low = sorted((d for d in drones if float(getattr(d, 'battery', 100.0)) <= threshold),
                 key=lambda d: (float(d.battery), str(d.id)))
    reserves = sorted((d for d in drones if float(getattr(d, 'battery', 0.0)) >= reserve_min and
                       getattr(d, 'state', None) in ('grounded', 'landed')),
                      key=lambda d: (-float(d.battery), str(d.id)))
    return tuple((str(a.id), str(b.id)) for a, b in zip(low, reserves) if a is not b)


def filter_sector_detections(sector, detections, plugin_id=None):
    import plugins

    specs = [
        spec for spec in plugins.discover().values()
        if spec.sector == sector and (plugin_id is None or spec.id == plugin_id)
    ]
    if not specs:
        return ()
    allowed = frozenset(sorted(specs, key=lambda spec: spec.id)[0].extra.get('detection_classes', ()))
    return tuple(d for d in detections if str(getattr(d, 'label', '')).lower() in allowed)


def _execute_generic_action(action_number, drones, bounds):
    if action_number == 1:
        sites = [(float(d.position.x), float(d.position.z)) for d in drones]
        if not sites:
            return ()
        return voronoi_cells(sites, bounds)
    if action_number == 2:
        cx, cz = (bounds[0] + bounds[2]) / 2.0, (bounds[1] + bounds[3]) / 2.0
        return multi_angle_plan((cx, cz), max(1.0, min(bounds[2] - bounds[0],
                                                       bounds[3] - bounds[1]) / 8.0))
    return battery_relay_pairs(drones)


def execute_action(group, sector, action_number, drones, bounds, plugin_id=None):
    if action_number not in (1, 2, 3):
        raise ValueError('action_number must be 1, 2 or 3')
    if group not in profiles.allowed_groups(profiles.build_mode()):
        raise PermissionError(f'{group!r} actions are not enabled in {profiles.build_mode()} mode')
    if group == 'defence':
        spec = _plugin_spec(group, sector, plugin_id)
        if spec is None:
            raise ValueError(f'no defence plugin is available for sector {sector!r}')
        module = importlib.import_module(spec.mission.__module__)
        handler = getattr(module, 'perform_sector_action', None)
        if handler is not None:
            return handler(sector, action_number, drones, bounds)
        return _execute_generic_action(action_number, drones, bounds)
    if group != 'civilian':
        raise ValueError(f'unsupported plugin group {group!r}')
    return _execute_generic_action(action_number, drones, bounds)
