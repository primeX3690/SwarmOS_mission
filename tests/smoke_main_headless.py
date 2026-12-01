"""OPTIONAL: poora main.py loop bina window-block ke step karta hai (display chahiye). Real formation.py/mesh deps repo mein hone chahiye.
Run: python tests/smoke_main_headless.py"""
import sys, os, types, time as _t
ROOT=os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.insert(0, ROOT); os.chdir(ROOT)
try:
    import ursina
except ImportError:
    sys.path.insert(0, os.path.join(ROOT, 'tests', 'ursina_stub')); import ursina
from ursina import time as utime
src=open(ROOT+'/main.py').read().replace('\napp.run()','\n')
main=types.ModuleType('main'); main.__dict__['__file__']=ROOT+'/main.py'
print('exec main...',flush=True)
exec(compile(src,'main.py','exec'), main.__dict__)
print('main loaded',flush=True)
def step(n, dt=1/60):
    t0=_t.time()
    for _ in range(n):
        utime.dt = dt
        main.update()
    print('  %d frames in %.1fs'%(n,_t.time()-t0),flush=True)
step(180)
print("states", {d.state for d in main.drones}, "nav", main.nav_stats, flush=True)
main.input('g'); step(300)
print("GNSS denied 5s:", main.nav_stats, flush=True)
main.input('3'); step(120)
main.input('j'); step(300)
print("jammer:", main.rf_label.text, flush=True)
print("states", sorted({d.state for d in main.drones}), "compromised", sum(d.compromised for d in main.drones), flush=True)
main.input('m'); main.input('o'); main.input('t'); step(300)
print("modeB done", main.nav_label.text, flush=True)
for k in ['u','u','u','e','h','g','k','l']:
    main.input(k); step(60)
print("OK all keys; drones", len(main.drones), main.nav_label.text, flush=True)
# --- v3 ops overlay: F1..F9 ---
for k in ['f9','f1']:
    main.input(k); step(120)
for k in ['f8','f3','f2','f4','f4','f7','f6','f5']:
    main.input(k); step(120)
print('OPS HUD:', main.ops_label.text.replace(chr(10),' || ')[:300], flush=True)
print('OK ops keys; drones', len(main.drones), flush=True)
