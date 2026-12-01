"""
build_variant.py — separate builds: CIVILIAN (Mode B) / DEFENCE (Mode A) / FULL   (brief point D)
===============================================================================================
    python build_variant.py civilian --out dist [--zip]
    python build_variant.py defence  --out dist
    python build_variant.py full     --out dist
    python build_variant.py civilian --sector railway --out dist        # ONE sector: core + civilian profile + railway plugin only
    python build_variant.py defence  --sector surveillance --out dist   # sector list: --sector a,b

Kya hota hai:
  * (vendor-only tool: build_variant.py + its test are NOT shipped inside customer builds)
  * repo copy hota hai, OTHER group ka plugin folder (plugins/defence ya plugins/civilian) + uske docs/tests EXCLUDE.
  * `_build_flags.py` likha jaata hai (BUILD_MODE locked, build id, sha256 manifest) — profiles.py isse env override ignore karta hai.
  * LEAK SCAN: output tree mein excluded group ke markers (module names / use-case ids) dhundha jaata hai; mile to build FAIL.
  * MANIFEST.sha256: har file ka hash; `python build_variant.py verify <dir>` tamper check.
"""
import argparse
import hashlib
import os
import re
import shutil
import sys
import zipfile

ROOT = os.path.dirname(os.path.abspath(__file__))
SKIP_DIRS = {'__pycache__', '.git', 'dist', 'reports_tmp', '.pytest_cache'}
GROUP_EXCLUDE = {
    'civilian': {'dirs': ['plugins/defence'], 'files': ['docs/USECASES_DEFENCE.md', 'tests/test_plugins_defence.py', 'build_variant.py', 'tests/test_profiles.py', 'tests/test_sector_build.py', 'docs/USECASES.md', 'docs/ARCHITECTURE_TREE.md', 'docs/SECTORS.md', 'tools/gen_tree.py', 'tools/gen_sectors.py', 'tools/gen_usecases.py'],
                 'markers': ['plugins.defence', 'def.recon', 'def.overwatch', 'def.contain_track', 'contain_track', 'ISR area']},
    'defence': {'dirs': ['plugins/civilian'], 'files': ['docs/USECASES_CIVILIAN.md', 'tests/test_plugins_civilian.py', 'build_variant.py', 'tests/test_profiles.py', 'tests/test_sector_build.py', 'docs/USECASES.md', 'docs/ARCHITECTURE_TREE.md', 'docs/SECTORS.md', 'tools/gen_tree.py', 'tools/gen_sectors.py', 'tools/gen_usecases.py'],
                'markers': ['plugins.civilian', 'civil.agri', 'civil.mining', 'civil.sar', 'civil.perimeter', 'civil.linear_patrol']},
    'full': {'dirs': [], 'files': [], 'markers': []},
}
BIG_OUTPUT_DIRS = ['reports']     # keep (small); nothing excluded
# product-wide documents / checkers that name plugins of BOTH groups (vendor-only, never shipped inside a civilian / defence / sector build)
VENDOR_ONLY = ['docs/TARGET_APPLICATIONS.md', 'docs/REQUIREMENTS_TRACE.md', 'reports/REQUIREMENTS_STATUS.md', 'tools/verify_requirements.py']
for _g in ('civilian', 'defence'):
    GROUP_EXCLUDE[_g]['files'] += VENDOR_ONLY


_SECTOR_RE = re.compile(r"^SECTOR\s*=\s*['\"]([a-z_]+)['\"]", re.M)
GROUP_DIR = {'civilian': 'plugins/civilian', 'defence': 'plugins/defence'}


def plugin_sectors(src):
    """{group: {module_file: sector}} read from each plugin's `SECTOR = '...'` line."""
    out = {}
    for g, d in GROUP_DIR.items():
        out[g] = {}
        full = os.path.join(src, d)
        if os.path.isdir(full):
            for fn in sorted(os.listdir(full)):
                if fn.endswith('.py') and fn != '__init__.py':
                    m = _SECTOR_RE.search(open(os.path.join(full, fn), encoding='utf-8').read())
                    if m:
                        out[g][fn] = m.group(1)
    return out


def sector_exclusions(variant, sectors, src):
    """Extra excluded files + leak markers so a sector build carries ONLY the chosen sector(s)."""
    group = {'civilian': 'civilian', 'defence': 'defence'}[variant]
    table = plugin_sectors(src)[group]
    unknown = set(sectors) - set(table.values())
    if unknown:
        raise SystemExit(f"unknown sector(s) {sorted(unknown)} for {variant}; available: {sorted(set(table.values()))}")
    files, markers = [], []
    prefix = 'civil' if group == 'civilian' else 'def'
    for fn, sec in table.items():
        if sec in sectors:
            continue
        mod = fn[:-3]
        files.append(f"{GROUP_DIR[group]}/{fn}")
        markers += [f"plugins.{group}.{mod}", f"{prefix}.{mod}", f"'{sec}_ai'"]
    # group-wide tests/docs list every sector -> vendor-only, not shipped in a sector build
    files += ['docs/ARCHITECTURE_TREE.md', 'tools/gen_tree.py', 'tools/gen_sectors.py', 'tools/gen_usecases.py', 'tests/test_plugins_civilian.py', 'tests/test_plugins_defence.py', 'docs/USECASES_CIVILIAN.md', 'docs/USECASES_DEFENCE.md', 'docs/SECTORS.md']
    files += VENDOR_ONLY
    return files, sorted(set(markers))


def _skip(rel, excl):
    parts = rel.replace('\\', '/').split('/')
    if any(p in SKIP_DIRS for p in parts) or rel.endswith('.pyc'):
        return True
    r = rel.replace('\\', '/')
    return any(r == d or r.startswith(d + '/') for d in excl['dirs']) or r in excl['files']


def sha256_file(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for b in iter(lambda: f.read(1 << 16), b''):
            h.update(b)
    return h.hexdigest()


def build(variant, out_dir, src=ROOT, make_zip=False, sectors=None):
    variant = variant.lower()
    if variant not in GROUP_EXCLUDE:
        raise SystemExit(f"variant must be one of {sorted(GROUP_EXCLUDE)}")
    excl = {k: list(v) for k, v in GROUP_EXCLUDE[variant].items()}
    sectors = tuple(sectors or ())
    if sectors:
        if variant == 'full':
            raise SystemExit('--sector needs civilian or defence')
        xf, xm = sector_exclusions(variant, sectors, src)
        excl['files'] += xf
        excl['markers'] += xm
    dst = os.path.join(out_dir, f"swarmos-{variant}" + (('-' + '-'.join(sectors)) if sectors else ''))
    if os.path.exists(dst):
        shutil.rmtree(dst)
    files = []
    for dp, dn, fn in os.walk(src):
        rel_dir = os.path.relpath(dp, src)
        dn[:] = [d for d in dn if d not in SKIP_DIRS and not (os.path.abspath(os.path.join(dp, d)) == os.path.abspath(out_dir))]
        for f in fn:
            rel = os.path.normpath(os.path.join(rel_dir, f)) if rel_dir != '.' else f
            if _skip(rel, excl) or rel == '_build_flags.py':
                continue
            tgt = os.path.join(dst, rel)
            os.makedirs(os.path.dirname(tgt), exist_ok=True)
            shutil.copy2(os.path.join(src, rel), tgt)
            files.append(rel)
    mode = {'civilian': 'CIVILIAN', 'defence': 'DEFENCE', 'full': 'FULL'}[variant]
    manifest = {rel: sha256_file(os.path.join(dst, rel)) for rel in sorted(files)}
    build_id = hashlib.sha256(''.join(manifest.values()).encode()).hexdigest()[:16]
    with open(os.path.join(dst, '_build_flags.py'), 'w') as f:
        f.write(f'"""Generated by build_variant.py — DO NOT EDIT. Locks the product profile + sector(s)."""\nBUILD_MODE = {mode!r}\nSECTORS = {sectors!r}\nBUILD_ID = {build_id!r}\n')
    manifest['_build_flags.py'] = sha256_file(os.path.join(dst, '_build_flags.py'))
    with open(os.path.join(dst, 'MANIFEST.sha256'), 'w') as f:
        for rel, h in sorted(manifest.items()):
            f.write(f"{h}  {rel}\n")
    leaks = leak_scan(dst, excl['markers'])
    if leaks:
        shutil.rmtree(dst)
        raise SystemExit("LEAK: excluded-group markers found in build:\n" + "\n".join(leaks))
    if make_zip:
        zp = dst + '.zip'
        with zipfile.ZipFile(zp, 'w', zipfile.ZIP_DEFLATED) as z:
            for rel in sorted(manifest) + ['MANIFEST.sha256']:
                z.write(os.path.join(dst, rel), os.path.join(os.path.basename(dst), rel))
        return dst, zp
    return dst, None


def leak_scan(dst, markers):
    bad = []
    for dp, _, fn in os.walk(dst):
        for f in fn:
            if not f.endswith(('.py', '.md', '.txt', '.json', '.yml', 'Dockerfile')) and not f.startswith('Dockerfile'):
                continue
            p = os.path.join(dp, f)
            try:
                txt = open(p, encoding='utf-8', errors='ignore').read()
            except OSError:
                continue
            for m in markers:
                if m in txt:
                    bad.append(f"{os.path.relpath(p, dst)}: contains {m!r}")
    return bad


def verify(dirpath):
    bad = []
    for line in open(os.path.join(dirpath, 'MANIFEST.sha256')):
        h, rel = line.rstrip('\n').split('  ', 1)
        p = os.path.join(dirpath, rel)
        if not os.path.exists(p) or sha256_file(p) != h:
            bad.append(rel)
    return bad


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('variant', help='civilian | defence | full | verify')
    ap.add_argument('target', nargs='?', help='dir for verify')
    ap.add_argument('--out', default='dist')
    ap.add_argument('--zip', action='store_true')
    ap.add_argument('--sector', default='', help='comma list; civilian: agri,mining,railway,utilities,building_inspection,delivery,corporate,government,rescue,security | defence: surveillance,convoy_security')
    a = ap.parse_args()
    if a.variant == 'verify':
        b = verify(a.target)
        print('OK: all files match MANIFEST' if not b else f'TAMPERED: {b}')
        sys.exit(1 if b else 0)
    d, z = build(a.variant, a.out, make_zip=a.zip, sectors=[s for s in a.sector.split(',') if s])
    print('built', d, z or '')
