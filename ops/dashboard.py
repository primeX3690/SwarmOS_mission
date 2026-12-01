"""
ops/dashboard.py — one-file offline HTML dashboard for the 8–10 drone demonstrator.

Runs a scripted surveillance mission with the incidents an evaluator asks for — COMMUNICATION FAILURE (GPS + ground link cut), BATTERY FAILURE,
a THREAT, a COMPROMISED drone, a forged message, a DESTROYED drone — records everything and writes ONE self-contained HTML file
(no CDN, no server): live map replay, KPIs, battery bars, event log and an incident timeline you can scrub.

    python -m ops.dashboard --out reports/dashboard.html [--drones 10] [--seed 7]
"""
import argparse
import json
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from ops.engine import OpsConfig
from ops.headless import make_swarm, tick
from ops import sitrep
import config

RECT = (-150, -100, 150, 100)
KINDS = ('vehicle', 'intruder', 'fence_breach', 'person', 'smoke', 'heat_signature', 'unknown_uav', 'cache')


def record(drones=10, reserves=2, seed=7, seconds=420, sample=1.0):
    cfg = OpsConfig(speed=8.0, comm_range=300.0, swath=25.0, home_latlon=(26.7606, 83.3732))
    eng, ds = make_swarm(drones, reserves=reserves, seed=seed, time_scale=2.0, cfg=cfg)
    rng = random.Random(seed)
    planted = []
    for i, k in enumerate(KINDS):
        p = (rng.uniform(RECT[0] + 15, RECT[2] - 15), rng.uniform(RECT[1] + 15, RECT[3] - 15))
        eng.spawn_anomaly(p, kind=k)
        planted.append({'id': eng.world_anomalies[-1]['id'], 'kind': k, 'x': round(p[0], 1), 'z': round(p[1], 1)})
    script = [
        (0, 'MISSION UPLOAD', '#4dd0e1', lambda: eng.upload_mission({'kind': 'area_coverage', 'rect': list(RECT), 'n_strips': drones, 'swath': 25.0})),
        (25, 'COMM FAILURE: GPS + ground link cut', '#ff7043', lambda: (eng.cut_gps(True), eng.cut_ground_link(True))),
        (55, 'BATTERY FAILURE: 2 drones', '#ffca28', lambda: [setattr(d, 'battery', config.OPS_SWAP_BATTERY - 1) for d in
                                                              [x for x in ds if x.state == 'flying' and eng.agents[str(x.id)].my][:2]]),
        (75, 'THREAT appears', '#ef5350', lambda: eng.spawn_threat((60.0, 20.0))),
        (40, 'DRONE COMPROMISED (key captured)', '#ab47bc', lambda: eng.hack(5, offset=(70.0, 0.0))),
        (105, 'FORGED MESSAGE injected', '#ab47bc', lambda: eng.inject_forged(2)),
        (115, 'DRONE DESTROYED', '#e53935', lambda: eng.kill(3)),
        (135, 'THREAT leaves', '#66bb6a', lambda: eng.clear_threat('T1')),
        (150, 'COMM RESTORED', '#66bb6a', lambda: (eng.cut_gps(False), eng.cut_ground_link(False))),
    ]
    done_i, frames, events, ev_i, t, next_s = set(), [], [], 0, 0.0, 0.0
    dt = 0.1
    while t < seconds:
        for i, (ts, label, col, fn) in enumerate(script):
            if t >= ts and i not in done_i:
                done_i.add(i)
                fn()
        tick(eng, dt)
        t += dt
        if t >= next_s:
            next_s += sample
            dn, tot = eng.tasks_progress()
            found = sorted({a[1].split('|')[0].split('(')[1].rstrip(') ') for a in eng.alerts if 'ANOMALY' in a[1]})
            frames.append({'t': round(t, 1), 'd': [[str(d.id), round(d.position.x, 1), round(d.position.z, 1), d.state, round(d.battery, 1),
                                                   int(bool(eng.agents[str(d.id)].captured)), int(bool(getattr(d, 'gnss_denied', False)))] for d in ds],
                           'done': dn, 'total': tot, 'found': found, 'g': int(eng.ground_link_up), 'gps': int(not eng.cut_gps_all), 'mode': eng.online_mode,
                           'threat': eng.threats['T1']['pos'] if 'T1' in eng.threats else None,
                           'air': sum(1 for d in ds if d.state == 'flying'), 'alive': sum(1 for d in ds if d.state != 'destroyed'),
                           'evd': eng.stats.get('evidence_delivered', 0), 'rej': sum(eng.rejects.values()) if isinstance(eng.rejects, dict) else eng.rejects})
        while ev_i < len(eng.events):
            e = eng.events[ev_i]
            ev_i += 1
            events.append([e[0], e[1], e[2][:110]])
        if dn == tot and tot and all(d.state in ('landed', 'destroyed') for d in ds) and t > 180:
            break
    rep = sitrep.build(eng, 'Surveillance demonstrator — situation report')
    m = eng.metrics
    lat = []                                   # first loss declaration AFTER the kill (earlier false suspicions self-heal and are not counted)
    for k, kt in m['kill_t'].items():
        ts = [e[0] for e in eng.events if e[2].startswith(f'DRONE_LOST|{k}|') and e[0] >= kt]
        if ts:
            lat.append(round(min(ts) - kt, 2))
    rev = [round(m['revoke_t'][k] - m['hack_t'][k], 2) for k in m['hack_t'] if k in m['revoke_t']]
    kp = {'mission_pct': rep['mission']['progress_pct'], 'planted': len(planted), 'detected': len(rep['findings']), 'rotations': eng.stats['rotations'],
          'loss_detect_s': lat, 'revoke_s': rev, 'forged_rejected': rep['comms']['forged_messages_rejected'], 'collisions': eng.stats['collisions'],
          'min_sep_m': round(eng.stats['min_sep'], 2), 'ledger': rep['ledger']['status'], 'evidence_verified': len(rep['evidence']['delivered_verified']),
          'sim_seconds': round(t)}
    data = {'frames': frames, 'events': events, 'incidents': [{'t': s[0], 'label': s[1], 'color': s[2]} for s in script], 'planted': planted,
            'rect': RECT, 'kpis': kp, 'title': f"SwarmOS demonstrator — {drones} drones (+{reserves} reserve), surveillance, comm failure, battery failure, recovery"}
    return data, rep


HTML = r"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>SwarmOS demonstrator dashboard</title><style>
:root{--bg:#0f1318;--panel:#171d25;--ink:#e6edf3;--mut:#8b98a5;--ok:#66bb6a;--bad:#ef5350;--warn:#ffca28;--acc:#4dd0e1}
@media (prefers-color-scheme:light){:root{--bg:#f3f5f8;--panel:#fff;--ink:#14202b;--mut:#5b6b7a}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:14px/1.4 system-ui,Segoe UI,Roboto,sans-serif}
header{padding:12px 16px;border-bottom:1px solid #2a3440}h1{font-size:17px;margin:0}small{color:var(--mut)}
main{display:grid;grid-template-columns:minmax(0,1.5fr) minmax(300px,1fr);gap:12px;padding:12px}@media(max-width:900px){main{grid-template-columns:1fr}}
.panel{background:var(--panel);border:1px solid #2a3440;border-radius:8px;padding:10px}canvas{width:100%;height:auto;display:block;background:#0b0f14;border-radius:6px}
.kpis{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}.k{background:#0000001a;border-radius:6px;padding:6px 8px}.k b{display:block;font-size:19px}.k span{color:var(--mut);font-size:11px}
.bad{color:var(--bad)}.ok{color:var(--ok)}.warn{color:var(--warn)}
#bat{display:grid;grid-template-columns:repeat(2,1fr);gap:4px 10px;margin-top:8px}.b{font-size:11px}.bar{height:7px;background:#ffffff1f;border-radius:4px;overflow:hidden}.bar i{display:block;height:100%}
#log{height:210px;overflow:auto;font:11.5px/1.35 ui-monospace,Consolas,monospace;margin-top:8px;border-top:1px solid #2a3440;padding-top:6px}
.ctl{display:flex;gap:10px;align-items:center;margin-top:8px}input[type=range]{flex:1}button{background:var(--acc);border:0;border-radius:5px;padding:5px 12px;font-weight:600;cursor:pointer;color:#06222a}
#tl{position:relative;height:34px;margin-top:6px}.inc{position:absolute;top:0;font-size:10px;white-space:nowrap;border-left:2px solid;padding-left:3px;transform:rotate(0)}
h3{margin:12px 0 4px;font-size:13px;color:var(--mut);text-transform:uppercase;letter-spacing:.04em}
.legend span{margin-right:10px;font-size:11px;color:var(--mut)}
</style></head><body>
<header><h1 id="title"></h1><small>Offline replay of a simulated mission — every number below is read from the simulation record, nothing is typed in.</small></header>
<main><section class="panel"><canvas id="map" width="900" height="620"></canvas>
<div class="legend"><span>● flying</span><span style="color:#ffb74d">● returning</span><span style="color:#9e9e9e">● landed</span><span style="color:#e53935">✕ destroyed</span><span style="color:#ab47bc">◯ compromised (isolated)</span><span style="color:#ff7043">┅ GPS-denied</span><span style="color:#66bb6a">◆ anomaly found</span><span>◇ anomaly planted</span></div>
<div class="ctl"><button id="play">Pause</button><input id="sl" type="range" min="0" value="0" step="1"><b id="clock"></b><select id="spd"><option value="1">1×</option><option value="2">2×</option><option value="4" selected>4×</option><option value="8">8×</option></select></div>
<div id="tl"></div></section>
<section class="panel"><div class="kpis" id="kp"></div><h3>Battery</h3><div id="bat"></div><h3>Event log (from the signed ledger / engine)</h3><div id="log"></div>
<h3>Final result</h3><div id="fin"></div></section></main>
<script>const D=__DATA__;
const $=id=>document.getElementById(id),cv=$('map'),cx=cv.getContext('2d'),F=D.frames,R=D.rect;$('title').textContent=D.title;$('sl').max=F.length-1;
const PAD=40,W=cv.width,H=cv.height,sx=(W-2*PAD)/(R[2]-R[0]+60),sz=(H-2*PAD)/(R[3]-R[1]+60),S=Math.min(sx,sz);
const X=x=>W/2+(x-(R[0]+R[2])/2)*S,Y=z=>H/2-(z-(R[1]+R[3])/2)*S;let i=0,playing=true,last=0;
const COL={flying:'#4dd0e1',takeoff:'#80cbc4',rth:'#ffb74d',landed:'#9e9e9e',destroyed:'#e53935',grounded:'#9e9e9e'};
function draw(){const f=F[i];cx.clearRect(0,0,W,H);cx.fillStyle='#0b0f14';cx.fillRect(0,0,W,H);
cx.strokeStyle='#33414f';cx.setLineDash([6,5]);cx.strokeRect(X(R[0]),Y(R[3]),(R[2]-R[0])*S,(R[3]-R[1])*S);cx.setLineDash([]);
cx.fillStyle='#8b98a5';cx.font='11px sans-serif';cx.fillText('mission area',X(R[0])+4,Y(R[3])+13);cx.fillText('base',X(0)+6,Y(0)+4);cx.beginPath();cx.arc(X(0),Y(0),4,0,7);cx.fill();
for(const a of D.planted){const fd=f.found.includes(a.kind);cx.strokeStyle=cx.fillStyle=fd?'#66bb6a':'#8b98a5';const x=X(a.x),y=Y(a.z);cx.beginPath();cx.moveTo(x,y-7);cx.lineTo(x+6,y);cx.lineTo(x,y+7);cx.lineTo(x-6,y);cx.closePath();fd?cx.fill():cx.stroke();cx.font='10px sans-serif';cx.fillText(a.kind,x+8,y+3)}
if(f.threat){const x=X(f.threat[0]),y=Y(f.threat[1]);cx.strokeStyle='#ef5350';cx.fillStyle='#ef535055';cx.beginPath();cx.arc(x,y,9,0,7);cx.fill();cx.setLineDash([3,3]);cx.beginPath();cx.arc(x,y,25*S,0,7);cx.stroke();cx.setLineDash([]);cx.fillStyle='#ef5350';cx.fillText('THREAT',x+12,y)}
for(let k=Math.max(0,i-18);k<i;k++){for(const d of F[k].d){if(d[3]==='destroyed')continue;cx.fillStyle=(COL[d[3]]||'#999')+'44';cx.fillRect(X(d[1]),Y(d[2]),2,2)}}
for(const d of f.d){const x=X(d[1]),y=Y(d[2]);if(d[3]==='destroyed'){cx.strokeStyle='#e53935';cx.lineWidth=2;cx.beginPath();cx.moveTo(x-5,y-5);cx.lineTo(x+5,y+5);cx.moveTo(x+5,y-5);cx.lineTo(x-5,y+5);cx.stroke();cx.lineWidth=1;continue}
cx.fillStyle=COL[d[3]]||'#999';cx.beginPath();cx.arc(x,y,5,0,7);cx.fill();if(d[5]){cx.strokeStyle='#ab47bc';cx.beginPath();cx.arc(x,y,9,0,7);cx.stroke()}
if(d[6]){cx.strokeStyle='#ff7043';cx.setLineDash([2,2]);cx.beginPath();cx.arc(x,y,13,0,7);cx.stroke();cx.setLineDash([])}
cx.fillStyle='#e6edf3';cx.font='10px sans-serif';cx.fillText('D'+d[0],x+7,y-6)}
if(!f.g){cx.fillStyle='#ff7043';cx.font='bold 14px sans-serif';cx.fillText('GROUND LINK CUT — swarm continues on P2P mesh'+(f.gps?'':' · GPS DENIED'),14,22)}
const pct=f.total?Math.round(100*f.done/f.total):0,k=D.kpis;
$('kp').innerHTML=[['Mission',pct+'%',f.done+'/'+f.total+' tasks',''],['Airborne',f.air,'of '+f.alive+' alive','' ],['Anomalies',f.found.length+'/'+D.planted.length,'found (photo+GPS)',''],
['Ground link',f.g?'UP':'CUT','mode '+f.mode,f.g?'ok':'bad'],['GPS',f.gps?'OK':'DENIED','VIO/UWB nav',f.gps?'ok':'warn'],['Bad-auth msgs',f.rej,'rejected (forged / revoked key)','ok'],['Evidence',f.evd,'verified at command','' ],['Time',f.t.toFixed(0)+' s','simulated',''],['Lost',D.frames[0].d.length-f.alive,'drones destroyed',f.alive<D.frames[0].d.length?'bad':'']].map(a=>'<div class="k '+a[3]+'"><b>'+a[1]+'</b><span>'+a[0]+' · '+a[2]+'</span></div>').join('');
$('bat').innerHTML=f.d.map(d=>{const b=Math.max(0,Math.min(100,d[4])),c=b<25?'#ef5350':b<50?'#ffca28':'#66bb6a';return '<div class="b">D'+d[0]+' <span style="color:var(--mut)">'+d[3]+'</span><div class="bar"><i style="width:'+b+'%;background:'+c+'"></i></div></div>'}).join('');
$('clock').textContent=f.t.toFixed(0)+' s';$('sl').value=i;
const ev=D.events.filter(e=>e[0]<=f.t).slice(-60).reverse();$('log').innerHTML=ev.map(e=>'<div><span style="color:var(--mut)">'+e[0].toFixed(1)+'s</span> D'+e[1]+' '+e[2].replace(/</g,'&lt;')+'</div>').join('')}
$('fin').innerHTML='<div class="kpis">'+[['Mission complete',D.kpis.mission_pct+'%'],['Anomalies found',D.kpis.detected+'/'+D.kpis.planted],['Loss detected in',(D.kpis.loss_detect_s[0]??'-')+' s'],['Key revoked in',(D.kpis.revoke_s[0]??'-')+' s'],['Battery rotations',D.kpis.rotations],['Bad-auth rejected',D.kpis.forged_rejected],['Collisions',D.kpis.collisions],['Min separation',D.kpis.min_sep_m+' m'],['Ledger',D.kpis.ledger.split(' ')[0]]].map(a=>'<div class="k"><b>'+a[1]+'</b><span>'+a[0]+'</span></div>').join('')+'</div>';
const tl=$('tl'),T1=F[F.length-1].t;D.incidents.forEach((n,j)=>{const e=document.createElement('div');e.className='inc';e.style.left=(100*n.t/T1)+'%';e.style.borderColor=n.color;e.style.color=n.color;e.style.top=(j%3)*11+'px';e.textContent=n.label;tl.appendChild(e)});
$('sl').oninput=e=>{i=+e.target.value;draw()};$('play').onclick=()=>{playing=!playing;$('play').textContent=playing?'Pause':'Play'};
function loop(ts){if(playing&&ts-last>1000/(+$('spd').value)){last=ts;if(i<F.length-1){i++;draw()}else{playing=false;$('play').textContent='Replay';i=-1}}requestAnimationFrame(loop)}
$('play').addEventListener('click',()=>{if(i===-1||i===F.length-1){i=0;playing=true;$('play').textContent='Pause'}});draw();requestAnimationFrame(loop);
</script></body></html>"""


def render(data, path):
    blob = json.dumps(data, separators=(',', ':')).replace('</', '<\\/')
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(HTML.replace('__DATA__', blob))
    return path


def main(argv=None):
    ap = argparse.ArgumentParser(description="SwarmOS offline HTML dashboard")
    ap.add_argument('--out', default=os.path.join(ROOT, 'reports', 'dashboard.html'))
    ap.add_argument('--drones', type=int, default=10)
    ap.add_argument('--seed', type=int, default=7)
    ap.add_argument('--seconds', type=int, default=420)
    a = ap.parse_args(argv)
    data, rep = record(a.drones, 2, a.seed, a.seconds)
    render(data, a.out)
    base = os.path.splitext(a.out)[0]
    json.dump(rep, open(base + '_situation_report.json', 'w'), indent=1)
    open(base + '_situation_report.md', 'w').write(sitrep.to_markdown(rep))
    print('dashboard:', a.out, '| frames', len(data['frames']), '| KPIs', data['kpis'])
    return data


if __name__ == '__main__':
    main()
