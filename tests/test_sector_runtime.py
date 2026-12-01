"""Ships in EVERY build (incl. single-sector ones): whatever sector(s) this build contains must run end-to-end."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
try:
    import ursina  # noqa: F401
except ImportError:                                   # headless CI / sandbox
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ursina_stub'))
import plugins, profiles
from ops.headless import make_swarm, run


def test_installed_sectors_match_build_lock_and_each_runs():
    found = plugins.discover()
    assert found, "no plugin installed"
    locked = profiles.allowed_sectors()
    if locked is not None:
        assert {s.sector for s in found.values()} == set(locked), (locked, sorted(found))
    done = set()
    for pid, spec in found.items():
        if spec.sector in done:
            continue
        done.add(spec.sector)
        eng, ds = make_swarm(4, seed=31)
        plugins.launch(eng, pid, n_drones=4)
        run(eng, 320)
        if spec.mission()['kind'] == 'formation_patrol':        # formation sectors have no task list: must fly collision-free
            assert any(d.state == 'flying' for d in ds)
        else:
            assert eng.tasks_progress() == (4, 4), (pid, eng.tasks_progress())
        assert eng.stats['collisions'] == 0
        assert spec.extra.get('ai_slot', '').endswith('_ai')
