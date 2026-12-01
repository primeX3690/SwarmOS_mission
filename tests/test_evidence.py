"""Photo/video evidence: capture on problem, store while out of range / jammed, forward on return, integrity-checked."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import plugins
from evidence import EvidenceStore, OperatorInbox, SIM_SIZES
from ops.headless import make_swarm, run


def test_store_forward_resume_and_thumbnail_first():
    st, inbox = EvidenceStore('7'), OperatorInbox()
    ph = st.capture('photo', 'ANOMALY:crack', (10, 20), 1.0, critical=True)
    vd = st.capture('video', 'ANOMALY:crack', (10, 20), 1.1, critical=True)
    assert st.flush(inbox, link_up=False, bw_bytes_per_s=1e6, dt=1.0) == []           # out of range: stored, nothing sent
    assert not inbox.thumbs and len(st.pending()) == 2
    st.flush(inbox, True, 100_000, 1.0)                                               # first second: thumbnails of BOTH arrive first
    assert set(inbox.thumbs) == {ph.eid, vd.eid}
    done = []
    for k in range(60):                                                               # link flaps: resume must continue, not restart
        done += st.flush(inbox, link_up=(k % 3 != 0), bw_bytes_per_s=300_000, dt=1.0)
    assert set(done) == {ph.eid, vd.eid} and not st.pending()
    assert inbox.complete_items[vd.eid]['sha256'] == vd.sha256 and inbox.complete_items[ph.eid]['size'] == SIM_SIZES['photo']


def test_tampered_transfer_is_rejected_and_resent():
    st, inbox = EvidenceStore('1'), OperatorInbox()
    it = st.capture('photo', 'FAULT:GNSS_LOST', (0, 0), 0.0, critical=True)
    orig = inbox.receive_chunk
    state = {'bad': True}

    def evil(item, offset, data):
        if state['bad'] and offset == 0:
            data = b'\x00' + data[1:]
            state['bad'] = False
        orig(item, offset, data)
    inbox.receive_chunk = evil
    for _ in range(10):
        st.flush(inbox, True, 400_000, 1.0)
    assert inbox.rejected and inbox.rejected[0][1] == 'hash-mismatch'
    assert it.eid in inbox.complete_items                                              # resent clean copy was accepted


def test_store_full_evicts_normal_video_first_never_critical():
    st = EvidenceStore('2', max_bytes=4_000_000)
    crit = st.capture('video', 'ANOMALY:fire', (0, 0), 0, critical=True)
    st.capture('video', 'x', (0, 0), 1)
    st.capture('photo', 'y', (0, 0), 2)
    assert crit in st.items and st.evicted >= 1 and st.used() <= 4_000_000 + SIM_SIZES['video']


def test_engine_far_from_command_center_sends_on_return_and_after_jam():
    eng, ds = make_swarm(4, seed=41)
    eng.cfg.base = (0.0, 0.0); eng.cfg.ground_range = 400.0                            # operator uploads the mission while in range ...
    eng.upload_mission({'kind': 'area_coverage', 'rect': [-60, -40, 60, 40], 'n_strips': 4, 'swath': 10.0})
    eng.spawn_anomaly((-45.0, -30.0), kind='survivor')
    eng.cfg.base = (900.0, 900.0); eng.cfg.ground_range = 60.0                          # ... then the swarm is far from the command center
    run(eng, 140)
    pend = sum(len(a.evidence.pending()) for a in eng.agents.values())
    assert pend >= 2, pend                                                              # photo + video of the survivor stored on the drone
    assert not eng.operator_inbox.complete_items                                        # nothing could be delivered from out here
    eng.cut_ground_link(True)
    eng.cfg.base = (0.0, 0.0); eng.cfg.ground_range = 1000.0                            # back in range but ground link JAMMED
    run(eng, 20)
    assert not eng.operator_inbox.complete_items
    eng.cut_ground_link(False)                                                          # link back -> store-and-forward fires
    run(eng, 60)
    kinds = {v['kind'] for v in eng.operator_inbox.complete_items.values()}
    assert {'photo', 'video'} <= kinds, eng.operator_inbox.complete_items
    assert all(v['reason'].startswith('ANOMALY:survivor') or v['reason'].startswith('FAULT') for v in eng.operator_inbox.complete_items.values())
    assert eng.stats['evidence_delivered'] >= 2
    evs = ' '.join(e[2] for e in eng.events)
    assert 'EVIDENCE|' in evs                                                           # sha256 commitment is in the signed ledger events
