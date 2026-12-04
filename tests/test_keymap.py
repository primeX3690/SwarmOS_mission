import os
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, ROOT)

from ops import keymap


def test_keyboard_bindings_are_unique_and_use_only_free_letters():
    bindings = keymap.validate_keymap()
    assert len(bindings) == len(keymap.LEGACY_BINDINGS) + len(keymap.NEW_BINDINGS)
    assert dict(keymap.NEW_BINDINGS) == {
        'i': 'Gateway / offline P2P mesh toggle',
        'q': 'GPS dropout / VIO test',
        'v': 'Ground-link cut / edge-autonomy test',
        's': 'Mid-air reserve-node join',
        'r': 'Staggered return-to-home',
        'd': 'Vehicle-profile cycle',
        'b': 'Low-battery / relay test',
    }


def test_duplicate_binding_check_rejects_conflicts():
    original = keymap.NEW_BINDINGS
    try:
        keymap.NEW_BINDINGS = original + (('m', 'conflicting test action'),)
        try:
            keymap.validate_keymap()
            assert False, 'duplicate key should fail at startup'
        except RuntimeError as exc:
            assert "'m'" in str(exc)
    finally:
        keymap.NEW_BINDINGS = original
