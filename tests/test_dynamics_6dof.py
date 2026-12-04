import math

from core.dynamics_6dof import Dynamics6DOF, RigidBodyState
from core.ekf_fusion import EKF3


def test_quadrotor_banks_to_accelerate_and_recovers_level_under_wind():
    hovering = Dynamics6DOF(
        'QUADCOPTER',
        RigidBodyState((0.0, 10.0, 0.0), (0.0, 0.0, 0.0)),
    )
    for _ in range(50):
        state = hovering.step((0.0, 0.0, 0.0), 0.02, target_altitude=10.0)
    assert math.hypot(state.velocity[0], state.velocity[2]) < 0.01
    assert max(abs(state.attitude[0]), abs(state.attitude[1])) < math.radians(1.0)

    dynamics = Dynamics6DOF(
        'QUADCOPTER',
        RigidBodyState((0.0, 10.0, 0.0), (4.0, 0.0, 0.0)),
    )
    max_roll = 0.0
    for _ in range(25):
        state = dynamics.step((0.0, 0.0, 4.0), 0.02, target_altitude=10.0)
        max_roll = max(max_roll, abs(state.attitude[0]))
    assert max_roll > math.radians(5.0)
    assert abs(state.attitude[1]) > math.radians(2.0)

    gust_state = RigidBodyState(
        (0.0, 10.0, 0.0), (0.0, 0.0, 0.0), (0.25, -0.15, 0.0),
    )
    recovering = Dynamics6DOF('QUADCOPTER', gust_state)
    for _ in range(75):
        recovering.step((0.0, 0.0, 0.0), 0.02,
                        wind_acceleration=(2.0, 0.0, 1.0), target_altitude=10.0)
    for _ in range(200):
        state = recovering.step((0.0, 0.0, 0.0), 0.02, target_altitude=10.0)
    assert abs(state.attitude[0]) < math.radians(3.0)
    assert abs(state.attitude[1]) < math.radians(3.0)
    assert math.hypot(state.velocity[0], state.velocity[2]) < 0.1


def test_fixed_wing_banks_and_pitches_while_protecting_stall_speed():
    dynamics = Dynamics6DOF(
        'FIXED_WING',
        RigidBodyState((0.0, 10.0, 0.0), (4.0, 0.0, 0.0)),
    )
    max_roll = 0.0
    max_pitch = 0.0
    for _ in range(40):
        state = dynamics.step((0.0, 1.0, 4.0), 0.02, target_altitude=14.0)
        max_roll = max(max_roll, abs(state.attitude[0]))
        max_pitch = max(max_pitch, abs(state.attitude[1]))
    assert max_roll > math.radians(5.0)
    assert max_pitch > math.radians(5.0)
    assert math.hypot(state.velocity[0], state.velocity[2]) >= dynamics.profile.stall_speed


def test_ekf_fuses_gyro_rates_into_attitude_and_keeps_three_axis_velocity():
    estimator = EKF3()
    estimator.predict(accel=(0.0, 0.0, 0.0), dt=0.1, gyro=(0.2, -0.1, 0.3))
    assert len(estimator.velocity) == 3
    assert estimator.attitude[0] > 0.0
    assert estimator.attitude[1] < 0.0
    assert estimator.attitude[2] > 0.0
    assert estimator.update_attitude((0.0, 0.0, 0.0))
    assert abs(estimator.attitude[0]) < 0.02
