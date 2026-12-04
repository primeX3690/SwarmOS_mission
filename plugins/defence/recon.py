"""Wide-area reconnaissance / ISR sweep (surveillance only). Survives GPS/link denial (nav_modes + mesh autonomy)."""
from plugins import PluginSpec, register

SECTOR = 'surveillance'


def mission(rect=(-100, -60, 100, 60), n_drones=8, swath=20.0, **_):
    return {'kind': 'area_coverage', 'rect': list(rect), 'n_strips': n_drones, 'swath': swath, 'usecase': 'recon'}


register(PluginSpec(
    sector=SECTOR, id='def.recon', group='defence', title='ISR area reconnaissance',
    summary='Autonomous area split sweep with EO/IR; detections geo-tagged and hashed into the signed ledger; keeps working with ground link cut.',
    mission=mission, requires=('camera_eo', 'thermal'), optional=('rf_sensor', 'rtk'), frames=('small_quad', 'vtol_wing'),
    anomaly_kinds=('vehicle', 'personnel', 'emitter'), max_alt_m=350.0,
    extra={
        'ai_slot': 'surveillance_ai',
        'actions': ('Survey-zone split', 'EO/IR area inspection', 'Battery relay'),
        'detection_classes': ('vehicle', 'personnel', 'emitter'),
    },
    notes='HUD shows tactical altitude (e.g. 350 m AGL). Surveillance/sensing only — no weapon release logic in this codebase.'))
