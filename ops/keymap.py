"""Central keyboard binding registry for the Ursina simulation."""

LEGACY_BINDINGS = (
    ('f1', 'Mission upload'),
    ('f2', 'GPS and ground-link cut'),
    ('f3', 'Spawn threat'),
    ('f4', 'Kill or hack simulation'),
    ('f5', 'Return to home'),
    ('f6', 'Battery stress'),
    ('f7', 'Gateway mode cycle'),
    ('f8', 'Spawn anomaly'),
    ('f9', 'Use-case cycle'),
    ('p', 'Proof panel'),
    ('c', 'Camera frame'),
    ('m', 'Collective or individual mode'),
    ('1', 'Grid formation'),
    ('2', 'Circle formation'),
    ('3', 'V formation'),
    ('4', 'Expanding-square formation'),
    ('o', 'Obstacle toggle'),
    ('t', 'Threat flee mode'),
    ('y', 'Threat surround mode'),
    ('k', 'Drone loss simulation'),
    ('h', 'Coverage heatmap'),
    ('l', 'Landing sequence'),
    ('j', 'Jammer toggle'),
    ('u', 'Jammer mode cycle'),
    ('e', 'Navigation error display'),
    ('g', 'GNSS-denied toggle'),
)

NEW_BINDINGS = (
    ('i', 'Gateway / offline P2P mesh toggle'),
    ('q', 'GPS dropout / VIO test'),
    ('v', 'Ground-link cut / edge-autonomy test'),
    ('s', 'Mid-air reserve-node join'),
    ('r', 'Staggered return-to-home'),
    ('d', 'Vehicle-profile cycle'),
    ('b', 'Low-battery / relay test'),
)
NEW_BINDINGS_KEYS = frozenset(key for key, _ in NEW_BINDINGS)

# Separate from NEW_BINDINGS to preserve the established validate_keymap() return contract.
CONTEXT_BINDINGS = (
    ('x', 'Previous sector'),
    ('z', 'Next sector'),
    ('a', 'Sector action 1'),
    ('n', 'Sector action 2'),
    ('w', 'Sector action 3'),
)
CONTEXT_BINDINGS_KEYS = frozenset(key for key, _ in CONTEXT_BINDINGS)


def validate_keymap():
    """Raise at startup if any legacy or new action shares a keyboard key."""
    seen = {}
    for key, action in LEGACY_BINDINGS + NEW_BINDINGS + CONTEXT_BINDINGS:
        if key in seen:
            raise RuntimeError(
                f"duplicate keyboard binding {key!r}: {seen[key]} and {action}"
            )
        seen[key] = action
    return {key: seen[key] for key, _ in LEGACY_BINDINGS + NEW_BINDINGS}


def legend_lines():
    """Return concise, ordered legend rows for the HUD."""
    return (
        'F1 Mission  F2 GPS+Link  F3 Threat  F4 Kill/Hack  F5 RTH  F6 Battery  F7 Gateway  F8 Anomaly  F9 Sector',
        'M Mode  1-4 Formation  O Obstacle  T/Y Threat  K Loss  H Heatmap  L Land  J/U Jammer  E Nav  G GNSS  C Camera  P Proof',
        'I Mesh  Q GPS/VIO  V Link-cut  S Join  R Staggered RTH  D Vehicle profile  B Battery/relay',
        'X/Z Previous/Next sector  A/N/W Context actions 1/2/3',
    )
