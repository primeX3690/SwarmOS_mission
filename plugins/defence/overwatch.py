"""Convoy / asset overwatch & route security: swarm flies a protective formation around a moving asset's path."""
from plugins import PluginSpec, register

SECTOR = 'convoy_security'


def mission(path=((-150, 0), (0, 60), (150, 0)), speed=6.0, shape='circle', spacing=8.0, n_members=None, **_):
    return {'kind': 'formation_patrol', 'path': [list(p) for p in path], 'speed': speed, 'shape': shape, 'spacing': spacing,
            'loop': False, 'start_delay': 20.0, 'usecase': 'overwatch'}


register(PluginSpec(
    sector=SECTOR, id='def.overwatch', group='defence', title='Convoy / asset overwatch',
    summary='Decentralized formation (virtual leader along the asset path); slot ranks re-form automatically when a drone is lost.',
    mission=mission, requires=('camera_eo',), optional=('thermal', 'rf_sensor'), frames=('small_quad', 'medium_hex'),
    anomaly_kinds=('ambush_indicator', 'obstruction', 'emitter'), max_alt_m=350.0,
    extra={
        'ai_slot': 'convoy_security_ai',
        'actions': ('Route-sector split', 'Obstruction / route scan', 'Battery relay'),
        'detection_classes': ('ambush_indicator', 'obstruction', 'emitter'),
    }))
