"""
ops/sitrep.py — situation report + tamper-evident mission record.

build(eng) collects, from what the swarm actually did: mission progress, per-drone status, findings (geo-tagged, photo-hashed), delivered
evidence (sha-256 verified against the signed ledger), incidents (losses, revocations, rotations), comms state and ledger integrity.
The whole record is hashed (canonical JSON -> sha-256 "root") and signed with the mission authority's Ed25519 key; verify() recomputes the
root and checks the signature, so any later edit of a finding, location or evidence hash is detected.
"""
import hashlib
import json

INCIDENT_PREFIXES = ('DRONE_LOST', 'KEY_REVOKED', 'BATTERY_ROTATE', 'TRACKER_RELIEF', 'TANK_EMPTY', 'TANK_REFILLED', 'THREAT_CONFIRMED',
                     'THREAT_CLEARED', 'RTH', 'RELIEF', 'RTH_SYNC')


def _canon(obj):
    return json.dumps(obj, sort_keys=True, separators=(',', ':'), default=str).encode()


def build(eng, title='SwarmOS situation report'):
    done, total = eng.tasks_progress()
    findings, seen = [], set()
    for d in eng.drones:
        for r in d.mission_data.get('reports', []):
            if r['aid'] in seen:
                continue
            seen.add(r['aid'])
            t_det = next((a[0] for a in eng.alerts if f"({r['kind']})" in a[1] and r['photo'] in a[1]), None)
            findings.append({'id': r['aid'], 'kind': r['kind'], 'loc_m': r['loc'], 'gps': r.get('gps'), 'photo_sha10': r['photo'], 'by': r['by'],
                             't_detected_s': round(t_det, 1) if t_det is not None else None})
    findings.sort(key=lambda f: (f['t_detected_s'] is None, f['t_detected_s'], f['id']))
    inbox = eng.operator_inbox
    evidence = [{'eid': k, **{x: v[x] for x in ('reason', 'drone', 'kind', 'sha256', 'size')}, 'pos': list(v['pos']), 't': round(v['t'], 1)}
                for k, v in sorted(inbox.complete_items.items())]
    committed = len(inbox.committed)
    led_status, led_size = eng.ledger_status()
    rep = {
        'title': title, 'sim_time_s': round(eng.t, 1), 'mission': {'id': eng.mission_id, 'tasks_done': done, 'tasks_total': total,
                                                                     'progress_pct': round(100.0 * done / total, 1) if total else None},
        'drones': [{'id': str(d.id), 'state': d.state, 'battery_pct': round(d.battery, 1), 'compromised': bool(getattr(d, 'compromised', False))}
                   for d in eng.drones],
        'findings': findings,
        'evidence': {'delivered_verified': evidence, 'committed_in_ledger': committed, 'pending': max(committed - len(evidence), 0),
                     'rejected_hash_mismatch': len(inbox.rejected)},
        'incidents': [{'t': e[0], 'by': e[1], 'event': e[2].split('|')[0], 'detail': '|'.join(e[2].split('|')[1:])[:80]}
                      for e in eng.events if e[2].split('|')[0] in INCIDENT_PREFIXES],
        'comms': {'ground_link_up': eng.ground_link_up, 'gps_cut': eng.cut_gps_all, 'mode': eng.online_mode, 'uplink_up': eng.uplink_up,
                  'forged_messages_rejected': sum(eng.rejects.values()) if isinstance(eng.rejects, dict) else eng.rejects},
        'ledger': {'status': led_status, 'events': led_size},
    }
    body = {k: rep[k] for k in ('mission', 'findings', 'evidence', 'incidents', 'ledger')}
    root = hashlib.sha256(_canon(body)).hexdigest()
    rep['integrity'] = {'root_sha256': root, 'signature': None, 'signer_public_key': None}
    try:
        from crypto_identity import get_default_authority
        auth = get_default_authority()
        sig = auth._identity.sign(root.encode())
        pub = auth.trust.authority_public_key
        rep['integrity']['signature'] = sig.hex() if isinstance(sig, (bytes, bytearray)) else sig
        rep['integrity']['signer_public_key'] = pub.hex() if isinstance(pub, (bytes, bytearray)) else pub
        rep['integrity']['key_encoding'] = 'hex' if isinstance(pub, (bytes, bytearray)) else 'native'
        rep['integrity']['sig_encoding'] = 'hex' if isinstance(sig, (bytes, bytearray)) else 'native'
    except Exception:
        pass
    return rep


def verify(rep):
    """-> (ok, reason). Recomputes the root over the signed sections and checks the Ed25519 signature."""
    body = {k: rep[k] for k in ('mission', 'findings', 'evidence', 'incidents', 'ledger')}
    root = hashlib.sha256(_canon(body)).hexdigest()
    if root != rep['integrity']['root_sha256']:
        return False, 'root-mismatch (content changed after signing)'
    sig, pub = rep['integrity'].get('signature'), rep['integrity'].get('signer_public_key')
    if sig is None:
        return False, 'unsigned'
    from crypto_identity import verify_signature
    if rep['integrity'].get('key_encoding') == 'hex':
        pub = bytes.fromhex(pub)
    if rep['integrity'].get('sig_encoding') == 'hex':
        sig = bytes.fromhex(sig)
    return (True, 'ok') if verify_signature(pub, root.encode(), sig) else (False, 'bad-signature')


def to_markdown(rep):
    m, ev, c = rep['mission'], rep['evidence'], rep['comms']
    L = [f"# {rep['title']}", f"*simulated mission time {rep['sim_time_s']} s — mission {m['id']}*\n",
         f"**Mission progress:** {m['tasks_done']}/{m['tasks_total']} tasks ({m['progress_pct']}%)  |  **Ledger:** {rep['ledger']['status']} ({rep['ledger']['events']} events)  |  "
         f"**Comms:** ground link {'UP' if c['ground_link_up'] else 'CUT'}, GPS {'CUT' if c['gps_cut'] else 'ok'}, mode {c['mode']}, forged messages rejected {c['forged_messages_rejected']}\n",
         "## Findings (geo-tagged)", "| # | Kind | Local (m) | GPS | Photo | By | t (s) |", "|---|---|---|---|---|---|---|"]
    for i, f in enumerate(rep['findings'], 1):
        gps = f"{f['gps'][0]:.6f}, {f['gps'][1]:.6f}" if f['gps'] else '—'
        L.append(f"| {i} | {f['kind']} | {f['loc_m']} | {gps} | {f['photo_sha10']} | D{f['by']} | {f['t_detected_s']} |")
    L += [f"\n## Evidence — {len(ev['delivered_verified'])} delivered & sha-256 verified, {ev['pending']} pending, {ev['rejected_hash_mismatch']} rejected", "",
          "## Incidents", "| t (s) | Drone | Event | Detail |", "|---|---|---|---|"]
    for i in rep['incidents'][:40]:
        L.append(f"| {i['t']} | D{i['by']} | {i['event']} | {i['detail']} |")
    L += ["\n## Drones", "| Drone | State | Battery | Compromised |", "|---|---|---|---|"]
    for d in rep['drones']:
        L.append(f"| D{d['id']} | {d['state']} | {d['battery_pct']}% | {d['compromised']} |")
    ig = rep['integrity']
    L += [f"\n## Tamper-evidence\nroot sha-256 `{ig['root_sha256']}`  \nEd25519 signature `{(ig['signature'] or 'NONE')[:64]}…`  \nverify: `python -c \"import json,ops.sitrep as s; print(s.verify(json.load(open('situation_report.json'))))\"`"]
    return "\n".join(L) + "\n"
