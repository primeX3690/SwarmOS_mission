"""Shared civilian sector action labels and detector filtering."""

from ops.sector_algorithms import action_labels, filter_sector_detections


SECTOR_RULES = {
    'agri': ('crop', 'pest', 'dry_patch', 'waterlogging'),
    'rescue': ('survivor', 'person', 'heat_signature'),
    'railway': ('track_obstruction', 'crack', 'fastener', 'vegetation'),
    'utilities': ('insulator', 'crack', 'corrosion', 'vegetation'),
    'security': ('person', 'vehicle', 'perimeter_intrusion'),
    'mining': ('slope_change', 'stockpile', 'gas_leak', 'vehicle'),
    'building_inspection': ('crack', 'facade_damage', 'roof_damage'),
    'delivery': ('landing_pad', 'obstruction', 'person', 'vehicle'),
    'corporate': ('asset', 'person', 'roof_damage', 'vehicle'),
    'government': ('flood', 'road_damage', 'encroachment', 'obstruction'),
}


def detections_for_sector(sector, detections):
    return filter_sector_detections(sector, detections)
