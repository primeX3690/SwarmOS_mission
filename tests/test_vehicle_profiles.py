import math
import os
import sys
from types import SimpleNamespace

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, ROOT)
try:
    import ursina  # noqa: F401
except ImportError:
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ursina_stub'))

from ursina import Vec3
from core.vehicle_profiles import constrain_velocity, set_vehicle_profile


def _drone(profile, velocity):
    drone = SimpleNamespace(velocity=Vec3(*velocity), vehicle_profile='QUADCOPTER')
    set_vehicle_profile(drone, profile)
    return drone


def test_quadcopter_can_hover_and_move_holonomically():
    drone = _drone('QUADCOPTER', (0.0, 0.0, 0.0))
    constrain_velocity(drone, 0.1)
    assert drone.velocity == Vec3(0, 0, 0)

    drone.velocity = Vec3(0, 0, 2)
    constrain_velocity(drone, 0.1)
    assert drone.velocity.x == 0 and drone.velocity.z == 2


def test_fixed_wing_keeps_minimum_airspeed_and_limits_turn_rate():
    drone = _drone('FIXED_WING', (4.0, 0.0, 0.0))
    drone.vehicle_heading = 0.0
    drone.velocity = Vec3(0.0, 0.0, 4.0)
    constrain_velocity(drone, 0.1)

    assert math.hypot(drone.velocity.x, drone.velocity.z) >= 4.0 * 0.65
    assert abs(math.atan2(drone.velocity.z, drone.velocity.x)) <= (4.0 * 0.1) / (4.0 * 0.75) + 1e-8


def test_fixed_wing_uses_loiter_radius_when_commanded_to_hold():
    drone = _drone('FIXED_WING', (4.0, 0.0, 0.0))
    drone.velocity = Vec3(0, 0, 0)
    constrain_velocity(drone, 0.1)

    assert math.hypot(drone.velocity.x, drone.velocity.z) >= 4.0 * 0.65
    expected_turn = (4.0 * 0.65 * 0.1) / (4.0 * 0.75)
    assert math.isclose(drone.vehicle_heading, expected_turn, abs_tol=1e-8)


def test_jet_has_higher_airspeed_and_wider_turn_radius():
    drone = _drone('JET', (4.0, 0.0, 0.0))
    constrain_velocity(drone, 0.1)
    assert math.hypot(drone.velocity.x, drone.velocity.z) >= 4.0

    drone.velocity = Vec3(0.0, 0.0, 20.0)
    constrain_velocity(drone, 0.1)
    assert math.hypot(drone.velocity.x, drone.velocity.z) <= 4.0 * 2.25
    assert abs(math.atan2(drone.velocity.z, drone.velocity.x)) <= 0.1125 + 1e-8

    drone.velocity = Vec3(0, 0, 0)
    before = drone.vehicle_heading
    constrain_velocity(drone, 0.1)
    assert math.isclose(drone.vehicle_heading - before, 0.05, abs_tol=1e-8)


def test_profile_assignment_rejects_unknown_type():
    drone = SimpleNamespace()
    try:
        set_vehicle_profile(drone, 'unknown')
        assert False, 'unknown profile must be rejected'
    except ValueError:
        pass


def test_vehicle_cycle_key_applies_profile_to_the_fleet():
    from ops.headless import make_swarm
    from ops.ursina_bridge import OpsOverlay

    _, drones = make_swarm(3, seed=7)
    overlay = OpsOverlay(drones, lambda _message: None, lambda _event: None)
    assert overlay.key('d')
    assert {drone.vehicle_profile for drone in drones} == {'FIXED_WING'}
