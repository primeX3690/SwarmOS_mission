import os
import subprocess
import sys
from types import SimpleNamespace

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
ROOT = os.path.abspath(ROOT)
sys.path.insert(0, ROOT)
try:
    import ursina  # noqa: F401
except ImportError:
    sys.path.insert(0, os.path.join(ROOT, 'tests', 'ursina_stub'))

from ops import keymap
from ops.headless import make_swarm
from ops.ursina_bridge import OpsOverlay


def test_context_keys_are_unique_and_legacy_binding_return_shape_is_stable():
    bindings = keymap.validate_keymap()
    assert len(bindings) == len(keymap.LEGACY_BINDINGS) + len(keymap.NEW_BINDINGS)
    assert dict(keymap.CONTEXT_BINDINGS) == {
        'x': 'Previous sector',
        'z': 'Next sector',
        'a': 'Sector action 1',
        'n': 'Sector action 2',
        'w': 'Sector action 3',
    }


def test_sector_cycle_updates_dynamic_hud_and_actions_execute():
    _, drones = make_swarm(4, seed=19)
    legend = SimpleNamespace(text='')
    overlay = OpsOverlay(drones, lambda _message: None, lambda _event: None,
                         key_legend_label=legend)
    initial = overlay.current_plugin()
    assert 'X/Z Previous/Next sector' in legend.text
    assert 'Action A:' in legend.text and 'N:' in legend.text and 'W:' in legend.text
    assert overlay.key('z') and overlay.current_plugin() != initial
    assert overlay.key('a') and overlay._last_sector_result is not None
    assert overlay.key('n') and overlay.key('w')


def test_civilian_build_mode_never_imports_defence_missions():
    env = dict(os.environ, SWARMOS_BUILD_MODE='CIVILIAN')
    env['PYTHONPATH'] = os.pathsep.join((os.path.join(ROOT, 'tests', 'ursina_stub'), ROOT))
    code = (
        "import sys, plugins; plugins.discover(); "
        "assert f\"plugins.{'defence'}.missions\" not in sys.modules; "
        "assert not any(k.startswith('def.') for k in plugins.discover())"
    )
    result = subprocess.run([sys.executable, '-c', code], cwd=ROOT, env=env,
                            capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr
