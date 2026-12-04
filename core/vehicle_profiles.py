"""Vehicle-specific flight constraints and rigid-body parameters."""

import math
from dataclasses import dataclass

import config
from ursina import Vec3


@dataclass(frozen=True)
class VehicleProfile:
    name: str
    min_airspeed_factor: float
    max_airspeed_factor: float
    min_turn_radius_factor: float
    can_hover: bool
    holonomic: bool
    loiter_radius_factor: float
    mass_kg: float = 1.5
    inertia_tensor: tuple = ((0.03, 0.0, 0.0), (0.0, 0.05, 0.0), (0.0, 0.0, 0.04))
    drag_coefficient: float = 0.08
    stall_speed: float = 0.0
    max_bank_rad: float = math.radians(55.0)
    wing_area_m2: float = 0.0
    max_lift_coefficient: float = 0.0


_PROFILES = {
    'QUADCOPTER': VehicleProfile(
        'QUADCOPTER', 0.0, config.MAX_SPEED_FACTOR, 0.0, True, True, 0.0,
        1.5, ((0.03, 0.0, 0.0), (0.0, 0.05, 0.0), (0.0, 0.0, 0.04)),
        0.10, 0.0, math.radians(45.0), 0.0, 0.0,
    ),
    'FIXED_WING': VehicleProfile(
        'FIXED_WING', 0.65, 1.5, 0.75, False, False, 0.75,
        3.2, ((0.12, 0.0, 0.0), (0.0, 0.18, 0.0), (0.0, 0.0, 0.24)),
        0.035, config.DRONE_SPEED * 0.65, math.radians(50.0), 8.2, 1.5,
    ),
    'JET': VehicleProfile(
        'JET', 1.0, 2.25, 2.0, False, False, 2.0,
        8.0, ((0.45, 0.0, 0.0), (0.0, 0.62, 0.0), (0.0, 0.0, 0.78)),
        0.025, config.DRONE_SPEED, math.radians(60.0), 5.4, 1.5,
    ),
}


def get_profile(name):
    """Return a known vehicle profile, rejecting unsupported names."""
    try:
        return _PROFILES[str(name).upper()]
    except KeyError:
        raise ValueError(f"unknown vehicle profile {name!r}; expected one of {tuple(_PROFILES)}")


def set_vehicle_profile(drone, name):
    """Assign a profile to a drone and return the normalized profile."""
    profile = get_profile(name)
    drone.vehicle_profile = profile.name
    velocity = getattr(drone, 'velocity', None)
    if velocity is not None and math.hypot(velocity.x, velocity.z) > 1e-9:
        drone.vehicle_heading = math.atan2(velocity.z, velocity.x)
    return profile


def constrain_velocity(drone, dt, fallback_max_speed=None):
    """Apply hover, airspeed, and minimum-turn-radius constraints in place.

    The existing controller supplies a desired horizontal velocity. Multirotors
    retain that holonomic command; fixed-wing aircraft and jets instead turn
    toward it at a speed-dependent rate and cannot stop in flight.
    """
    profile = get_profile(getattr(drone, 'vehicle_profile', 'QUADCOPTER'))
    velocity = drone.velocity
    desired_speed = math.hypot(velocity.x, velocity.z)
    base_speed = float(config.DRONE_SPEED)
    profile_max_speed = base_speed * profile.max_airspeed_factor
    max_speed = (min(fallback_max_speed, profile_max_speed)
                 if profile.can_hover and fallback_max_speed is not None
                 else profile_max_speed)

    if profile.can_hover:
        horizontal_speed = min(desired_speed, max_speed)
        if desired_speed > max_speed and desired_speed > 0.0:
            scale = max_speed / desired_speed
            velocity.x *= scale
            velocity.z *= scale
        return max_speed

    min_speed = base_speed * profile.min_airspeed_factor
    horizontal_speed = max(min_speed, min(desired_speed, max_speed))

    current_heading = getattr(drone, 'vehicle_heading', math.atan2(velocity.z, velocity.x))
    loitering = desired_speed <= 1e-9
    if loitering:
        target_heading = current_heading
        radius = base_speed * profile.loiter_radius_factor
    else:
        target_heading = math.atan2(velocity.z, velocity.x)
        radius = base_speed * profile.min_turn_radius_factor
    max_turn = (horizontal_speed * dt / radius) if radius > 0.0 and dt > 0.0 else 0.0
    heading_delta = (max_turn if loitering else
                     (target_heading - current_heading + math.pi) % (2.0 * math.pi) - math.pi)
    heading = current_heading + max(-max_turn, min(max_turn, heading_delta))
    drone.vehicle_heading = heading
    drone.velocity = Vec3(
        math.cos(heading) * horizontal_speed,
        velocity.y,
        math.sin(heading) * horizontal_speed,
    )
    return max_speed
