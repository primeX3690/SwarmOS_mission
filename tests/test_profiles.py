"""profiles / plugin registry / build separation / fleet composition / custom-AI packages."""
import os, subprocess, sys, tempfile, time
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, ROOT)
import plugins, profiles, fleet, custom_ai, build_variant
from fleet import DroneSpec
from crypto_identity import DroneIdentity, get_default_authority


def test_profile_aliases_and_registry_gating():
    assert profiles._norm('A') == 'DEFENCE' and profiles._norm('military') == 'DEFENCE' and profiles._norm('B') == 'CIVILIAN'
    civ, dfn, full = set(plugins.discover('CIVILIAN')), set(plugins.discover('DEFENCE')), set(plugins.discover('FULL'))
    assert all(k.startswith('civil.') for k in civ) and all(k.startswith('def.') for k in dfn) if os.path.isdir(os.path.join(ROOT, 'plugins', 'defence')) else True
    if os.path.isdir(os.path.join(ROOT, 'plugins', 'defence')) and os.path.isdir(os.path.join(ROOT, 'plugins', 'civilian')):
        assert full == civ | dfn and not (civ & dfn)
        try:
            plugins.get('def.recon', 'CIVILIAN'); assert False
        except KeyError:
            pass


def _py(cwd, code):
    env = dict(os.environ, PYTHONPATH=os.pathsep.join([os.path.join(ROOT, 'tests', 'ursina_stub'), cwd]))
    env.pop('SWARMOS_BUILD_MODE', None)
    return subprocess.run([sys.executable, '-c', code], cwd=cwd, env=env, capture_output=True, text=True, timeout=120)


def test_build_variants_physically_separate_modes():
    if not (os.path.isdir(os.path.join(ROOT, 'plugins', 'defence')) and os.path.isdir(os.path.join(ROOT, 'plugins', 'civilian'))):
        return                                                       # running inside a single-mode build already
    with tempfile.TemporaryDirectory() as out:
        try:
            civ, _ = build_variant.build('civilian', out, src=ROOT)
            dfn, _ = build_variant.build('defence', out, src=ROOT)
        except SystemExit as e:
            raise AssertionError(f'variant build failed: {e}')
        assert not os.path.exists(os.path.join(civ, 'plugins', 'defence')) and not os.path.exists(os.path.join(dfn, 'plugins', 'civilian'))
        r = _py(civ, "import plugins,profiles; print(profiles.build_mode(), sorted(plugins.discover()))")
        assert r.returncode == 0 and r.stdout.startswith('CIVILIAN') and 'def.' not in r.stdout, (r.stdout, r.stderr[-300:])
        r = _py(civ, "import plugins.defence")
        assert r.returncode != 0 and 'ModuleNotFoundError' in r.stderr          # defence code is simply not there
        r = _py(dfn, "import plugins,profiles; print(profiles.build_mode(), sorted(plugins.discover()))")
        assert r.stdout.startswith('DEFENCE') and 'civil.' not in r.stdout, (r.stdout, r.stderr[-300:])
        r = _py(civ, "import os; os.environ['SWARMOS_BUILD_MODE']='FULL'; import profiles; print(profiles.build_mode(), profiles.is_locked())")
        assert r.stdout.strip() == 'CIVILIAN True'                                # env override ignored in a locked build
        assert build_variant.verify(civ) == []
        with open(os.path.join(civ, 'ops', 'engine.py'), 'a') as f: f.write('\n# tamper\n')
        assert 'ops/engine.py' in build_variant.verify(civ)


def test_core_never_imports_plugin_groups_directly():
    bad = []
    for dp, dn, fn in os.walk(ROOT):
        path_parts = set(os.path.normcase(os.path.normpath(dp)).split(os.sep))
        if any(os.path.normcase(x) in path_parts for x in ('plugins', 'dist', 'tests', '__pycache__')):
            continue
        for f in fn:
            if f.endswith('.py') and f not in ('build_variant.py',):
                t = open(os.path.join(dp, f), encoding='utf-8', errors='ignore').read()
                if 'plugins.civilian' in t or 'plugins.defence' in t:
                    bad.append(os.path.join(dp, f))
    assert not bad, bad


def test_mining_customer_gets_only_mining_capable_drones():
    inv = [DroneSpec('a', 'medium_hex', frozenset({'lidar', 'gas_sensor', 'rtk'})), DroneSpec('b', 'medium_hex', frozenset({'lidar', 'gas_sensor'})),
           DroneSpec('c', 'small_quad', frozenset({'camera_ms'})), DroneSpec('d', 'medium_hex', frozenset({'thermal'})),
           DroneSpec('e', 'heavy_lift', frozenset({'lidar', 'gas_sensor'})), DroneSpec('f', 'nano', frozenset({'lidar', 'gas_sensor'}))]
    r = fleet.compose('civil.mining', inv, n_needed=2, profile='FULL', reserve=1)
    ids = [d.drone_id for d in r['selected']]
    assert ids[0] == 'a' and set(ids) <= {'a', 'b', 'e'} and len(r['selected']) == 2 and len(r['reserves']) == 1
    assert 'c' in r['rejected'] and 'd' in r['rejected'] and 'f' in r['rejected'] and r['missing'] == 0
    assert fleet.compose('civil.mining', inv, n_needed=5, profile='FULL')['missing'] > 0


# ------------------------------------------------------------------ custom AI
def _setup():
    auth = get_default_authority()
    vendor = auth.enroll('vendor-acme-ai')
    ring = custom_ai.Keyring(); ring.trust('acme-ai', auth.trust.public_key('vendor-acme-ai'))
    man = lambda **k: custom_ai.ModelManifest(**{**dict(model_id='mine-gas-v1', version='1.0', vendor='acme-ai', customer='BharatMines',
                                                        use_case='mining', runner='threshold', ram_mb=2, mflops=1, inputs=['gas_ppm'], outputs=['detect']), **k})
    return vendor, ring, man


def test_custom_ai_package_verification_and_license():
    vendor, ring, man = _setup()
    pkg = custom_ai.AIPackage.create(man(), {'feature': 'gas_ppm', 'above': 50.0}, vendor)
    rt = custom_ai.AIRuntime('d1', 'medium_hex', ring, 'BharatMines')
    assert rt.load(pkg)[0] == 'onboard'
    bad = custom_ai.AIPackage(pkg.manifest, pkg.weights.replace(b'50.0', b'0.1'), pkg.signature)         # weights tampered
    for p, why in ((bad, 'hash'), (custom_ai.AIPackage(man(model_id='x'), pkg.weights, pkg.signature), 'signature')):
        try:
            custom_ai.AIRuntime('d2', 'medium_hex', ring, 'BharatMines').load(p); assert False, why
        except custom_ai.LoadError:
            pass
    try:
        custom_ai.AIRuntime('d3', 'medium_hex', ring, 'OtherCorp').load(pkg); assert False
    except custom_ai.LoadError as e:
        assert 'customer' in str(e)
    exp = custom_ai.AIPackage.create(man(expires=time.time() - 1), {'feature': 'gas_ppm', 'above': 50.0}, vendor)
    try:
        custom_ai.AIRuntime('d4', 'medium_hex', ring, 'BharatMines').load(exp); assert False
    except custom_ai.LoadError as e:
        assert 'expired' in str(e)
    rogue = get_default_authority().enroll('rogue')
    forged = custom_ai.AIPackage.create(man(), {'feature': 'gas_ppm', 'above': 1.0}, rogue)
    try:
        custom_ai.AIRuntime('d5', 'medium_hex', ring, 'BharatMines').load(forged); assert False
    except custom_ai.LoadError:
        pass


def test_custom_ai_hosting_by_airframe_tier():
    vendor, ring, man = _setup()
    big = man(model_id='big', runner='linear', ram_mb=2000, mflops=3000)
    assert custom_ai.resolve_host(big, 'medium_hex')[0] == 'onboard'
    assert custom_ai.resolve_host(big, 'small_quad', gateway_reachable=True)[0] == 'gateway'
    assert custom_ai.resolve_host(big, 'small_quad')[0] == 'reject'
    assert custom_ai.resolve_host(big, 'nano', online=True)[0] == 'cloud-analytics'
    tiny = man(ram_mb=1, mflops=1)
    assert custom_ai.resolve_host(tiny, 'nano')[0] == 'onboard'


def test_custom_ai_gates_engine_detections():
    from ops.headless import make_swarm, run
    import plugins
    vendor, ring, man = _setup()
    pkg = custom_ai.AIPackage.create(man(), {'feature': 'gas_ppm', 'above': 50.0}, vendor)
    eng, ds = make_swarm(3, seed=41)
    rt = custom_ai.AIRuntime('swarm', 'medium_hex', ring, 'BharatMines'); rt.load(pkg)
    readings = {'A1': 20.0, 'A2': 120.0}                              # sensor ppm at each anomaly
    eng.detector = custom_ai.as_detector(rt, 'mine-gas-v1', lambda agent, an: {'gas_ppm': readings[an['id']]})
    plugins.launch(eng, 'civil.mining', profile='FULL', rect=(-40, -30, 40, 30), n_drones=3, swath=10.0)
    eng.spawn_anomaly((-30.0, -20.0), 'gas_leak'); eng.spawn_anomaly((30.0, 20.0), 'gas_leak')
    run(eng, 150)
    texts = ' '.join(a[1] for a in eng.alerts)
    assert 'ANOMALY' in texts and len(eng.alerts) == 1                # only the 120 ppm site passes the model
