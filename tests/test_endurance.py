"""endurance.py — physical sanity (units, monotonicity, known regimes)."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from endurance import CATALOG, performance, power_w, air_density, payload_sweep, plan_sorties, swarm_capability, BatteryDrain


def test_hover_specific_power_is_realistic():
    for k in ('small_quad', 'medium_hex', 'heavy_lift'):
        f = CATALOG[k]; w_per_kg = power_w(f, 0.0, 0.0) / f.mass_empty
        assert 80 < w_per_kg < 320, (k, w_per_kg)           # real multirotors: ~100-250 W/kg hover


def test_endurance_realistic_and_drops_with_payload():
    f = CATALOG['small_quad']
    sw = payload_sweep(f)
    assert 10 < sw[0]['hover_min'] < 45, sw[0]['hover_min']
    ends = [s['max_endurance_min'] for s in sw]
    assert all(a > b for a, b in zip(ends, ends[1:])), ends


def test_forward_flight_beats_hover_for_endurance_and_range_speed_is_higher():
    f = CATALOG['small_quad']; r = performance(f)
    assert r['max_endurance_min'] > r['hover_min']                        # translational lift
    assert r['v_best_range'] > r['v_best_endurance'] > 0


def test_density_altitude_and_heat_hurt_multirotor():
    f = CATALOG['medium_hex']
    base = performance(f, 1.0)['hover_min']; high = performance(f, 1.0, alt_m=3000, delta_t_c=15)['hover_min']
    assert high < 0.9 * base and air_density(3000, 15) < 0.8 * air_density(0, 0)


def test_cold_battery_loses_energy():
    f = CATALOG['small_quad']
    assert performance(f, ambient_c=-10)['max_endurance_min'] < 0.85 * performance(f, ambient_c=25)['max_endurance_min']


def test_wind_changes_range_not_endurance():
    f = CATALOG['small_quad']
    calm, windy = performance(f, wind_ms=0), performance(f, wind_ms=8)
    assert abs(calm['max_endurance_min'] - windy['max_endurance_min']) < 1e-6
    assert windy['round_trip_radius_km'] < calm['round_trip_radius_km']


def test_fixed_wing_far_more_efficient_per_km_than_multirotor_corridor_patrol():
    fw, mr = performance(CATALOG['vtol_wing']), performance(CATALOG['small_quad'])
    assert fw['max_range_km'] > 3 * mr['max_range_km'], (fw['max_range_km'], mr['max_range_km'])
    assert fw['v_best_range'] > fw['v_best_endurance']


def test_overload_flagged_and_payload_clamped():
    f = CATALOG['small_quad']
    assert performance(f, payload_kg=99)['payload_kg'] == f.payload_max
    assert not performance(f, 0.8, alt_m=6000, delta_t_c=25)['lift_ok']     # too thin air for rated payload


def test_sortie_and_swarm_planning():
    s = plan_sorties(CATALOG['vtol_wing'], track_km=100, speed_ms=20)       # 100 km railway line
    assert s['sorties'] >= 1 and s['km_per_sortie'] > 10
    c = swarm_capability(CATALOG['small_quad'], 10, area_km2=1.0, swath_m=30, speed_ms=8, deadline_min=240)
    assert c['track_km'] > 30 and c['wall_min'] > 0 and c['meets_deadline'] in (True, False)


def test_battery_drain_hook_matches_endurance():
    f = CATALOG['small_quad']; d = BatteryDrain(f)
    t_s = 100.0 / d.pct_per_s(0.0)                                          # seconds from 100% to 0% of usable at hover
    assert 600 < t_s < 3000, t_s
