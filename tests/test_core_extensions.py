import os
import sys
from types import SimpleNamespace

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, ROOT)

from core.autonomy_manager import AutonomyManager
from core.ekf_fusion import EKF3
from core.mesh_tdma import MeshTDMAScheduler
from crypto_identity import DroneIdentity
from ops.landing_queue import LandingQueue


def test_tdma_authenticates_25_nodes_and_allocates_collision_free_slots():
    scheduler = MeshTDMAScheduler(max_nodes=25)
    for node_id in range(25):
        challenge = scheduler.begin_join(node_id)
        assert scheduler.complete_join(node_id, scheduler.make_join_proof(challenge))

    bases = [scheduler.slot_for(node_id) for node_id in range(25)]
    assert len(set(bases)) == 25
    packets = [
        scheduler.packet_slot(node_id, kind, {'state': kind}, 0)
        for node_id in range(25)
        for kind in ('VIO', 'BATTERY', 'DAG')
    ]
    packet_slots = [packet['slot'] for packet in packets]
    assert len(set(packet_slots)) == 75
    for packet in packets:
        scheduled = scheduler.packet_slot(
            packet['node_id'], packet['kind'], {}, packet['slot'] * scheduler.slot_ms + 5,
        )
        assert scheduled['transmit_now']
    assert scheduler.leave('0', scheduler.leave_token('0'))


def test_tdma_supports_trusted_ed25519_join_and_rejects_bad_proof():
    identity = DroneIdentity('trusted-node')
    scheduler = MeshTDMAScheduler(trusted_keys={identity.drone_id: identity.public_key})
    challenge = scheduler.begin_join(identity.drone_id)
    proof = scheduler.make_join_proof(challenge, identity)
    assert scheduler.complete_join(identity.drone_id, proof)

    bad = scheduler.begin_join('bad-node')
    assert not scheduler.complete_join('bad-node', b'invalid')


def test_ekf_fuses_vio_altitude_sensors_and_rejects_gps_outlier():
    estimator = EKF3(position=(0.0, 10.0, 0.0))
    estimator.predict(accel=(0.0, 0.0, 0.2), dt=0.1, wind_sigma=0.3, low_light=True)
    assert estimator.update_optical_flow(1.0, 2.0, quality=0.8, low_light=True)
    assert estimator.update_lidar_altitude(10.2)
    assert estimator.update_barometer(10.1)
    assert not estimator.update_gps((1000.0, 1000.0, 1000.0))
    assert estimator.rejected_gps == 1
    assert not estimator.update_gps((0.0, 10.0, 0.0), available=False)
    assert not estimator.gps_available
    assert estimator.velocity[0] > 0.0 and estimator.velocity[2] > 0.0
    assert 10.0 < estimator.position[1] < 10.3


def test_hybrid_autonomy_has_loss_and_recovery_hysteresis():
    manager = AutonomyManager(loss_hold_s=0.5, recovery_hold_s=1.0)
    assert manager.update(100.0, -90.0, 0.25) == manager.LINK_ACTIVE
    assert manager.update(100.0, -90.0, 0.3) == manager.EDGE_AUTONOMOUS
    assert manager.select_command('gcs', 'onboard') == 'onboard'
    assert manager.update(100.0, -70.0, 0.5) == manager.EDGE_AUTONOMOUS
    assert manager.update(100.0, -70.0, 0.6) == manager.LINK_ACTIVE
    assert manager.select_command('gcs', 'onboard') == 'gcs'


def test_landing_queue_is_fifo_deduplicated_and_staggers_both_operations():
    queue = LandingQueue(spacing_s=0.75)
    assert queue.enqueue('b') == 1
    assert queue.enqueue('b') == 1
    assert queue.enqueue('a') == 2
    assert queue.next_due(0.0) == 'b'
    assert queue.next_due(0.5) is None
    assert queue.next_due(0.75) == 'a'
    queue.enqueue('reserve', operation='takeoff')
    assert queue.next_due(0.0, operation='takeoff') == 'reserve'


def test_tdma_join_requires_a_fresh_challenge():
    scheduler = MeshTDMAScheduler()
    assert not scheduler.complete_join('missing', b'proof')
