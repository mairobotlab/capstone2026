"""Build the browser CAD viewer (cad/viewer/index.html + geom.js).

Reads the tessellated mesh from tessellate_step_mesh.py (cache/review-mesh.json.gz,
made from the STEP whose hash model-index.json records), welds and packs it into
viewer/geom.js, and copies viewer_template.html to viewer/index.html. Page text,
motion axes and the evidence rows shown come from viewer_config.json.

Geometry is never edited here: vertices are snapped to a grid and merged, and
degenerate triangles are dropped. Interference, motion and assembly verdicts
stay with the BRep audits; this output is display only.

    python cad/source/build_viewer.py
"""
from pathlib import Path
import gzip, json, base64, struct, shutil

HERE = Path(__file__).resolve().parent
O = HERE.parent
MODULE_KO = {'HEAD': '머리', 'CHEST': '가슴', 'ABDOMEN': '배'}


def evidence_rows(O, sha, spec):
    """Checks read straight from evidence/*.json, each tied to the STEP hash."""
    rows = []
    for fn, label in spec:
        d = json.loads((O / 'verification' / (fn + '.json')).read_text())
        assert d.get('source_step_sha256') == sha, fn + ' is not bound to the current STEP'
        n = d.get('checks', d.get('rays'))
        if n is None and isinstance(d.get('rows'), list):
            n = len(d['rows'])
        f = d.get('failures')
        if d.get('includes_expected_failures'):
            rows.append([label, '%d (반례 %d)' % (n, f), '표본'])
        elif f is None:
            rows.append([label, n, 'PASS' if d.get('pass_') else '표본'])
        else:
            rows.append([label, n, 'PASS' if f == 0 else 'FAIL'])
    return rows


def pack():
    cfg = json.loads((HERE / 'viewer_config.json').read_text())
    idx = json.loads((O / 'model-index.json').read_text())
    meta_parts = idx['parts']
    mesh = json.load(gzip.open(O / 'cache/review-mesh.json.gz', 'rt'))
    assert {p['name'] for p in mesh} == set(meta_parts), 'mesh part set differs from model-index'

    lo = [1e9] * 3
    hi = [-1e9] * 3
    for p in mesh:
        for t in p['tri']:
            for v in t:
                for i in range(3):
                    lo[i] = min(lo[i], v[i])
                    hi[i] = max(hi[i], v[i])
    sc = [(hi[i] - lo[i]) / 65535 for i in range(3)]

    verts, idx16, idx32, parts = bytearray(), bytearray(), bytearray(), []
    src = kept = 0
    for p in mesh:
        n = len(p['tri'])
        grid = 0.30 if n > 20000 else 0.05        # dense supplier bodies only
        vmap, vs, tris = {}, [], []
        for t in p['tri']:
            ii = []
            for v in t:
                k = (round(v[0] / grid), round(v[1] / grid), round(v[2] / grid))
                j = vmap.get(k)
                if j is None:
                    j = vmap[k] = len(vs)
                    vs.append([k[0] * grid, k[1] * grid, k[2] * grid])
                ii.append(j)
            if ii[0] != ii[1] and ii[1] != ii[2] and ii[0] != ii[2]:
                tris.append(ii)
        vo = len(verts) // 6
        for v in vs:
            verts += struct.pack('<3H', *[max(0, min(65535, int(round((v[i] - lo[i]) / sc[i])))) for i in range(3)])
        wide = len(vs) > 65535
        io = (len(idx32) // 4) if wide else (len(idx16) // 2)
        for t in tris:
            if wide:
                idx32 += struct.pack('<3I', *t)
            else:
                idx16 += struct.pack('<3H', *t)
        q = meta_parts[p['name']]
        src += n
        kept += len(tris)
        parts.append(dict(n=p['name'], k=p['kind'], m=p['module'], r=p['role'], vol=round(q['volume_mm3'], 1),
                          b=[round(x, 2) for x in q['bounds_mm']], note=q.get('note', ''),
                          vo=vo, vc=len(vs), io=io, ic=len(tris) * 3, w=1 if wide else 0))

    # Overall size and printed volume come from the recorded BRep bounds, not the mesh.
    bounds = [min(q['bounds_mm'][i] for q in meta_parts.values()) for i in range(3)] + \
             [max(q['bounds_mm'][i + 3] for q in meta_parts.values()) for i in range(3)]
    size = [round(bounds[i + 3] - bounds[i], 1) for i in range(3)]
    printed = [q for q in meta_parts.values() if q['kind'] == 'PRINT']
    per = idx['printed_per_module']
    checks = evidence_rows(O, idx['source_step_sha256'], cfg['evidence_checks'])
    blockers = cfg['blockers']
    passes = sum(1 for c in checks if c[2] == 'PASS')
    sampled = sum(1 for c in checks if c[2] == '표본')
    stats = [
        ['출력물', str(idx['printed_count']), '개 · 머리%d 가슴%d 배%d' % (per['HEAD'], per['CHEST'], per['ABDOMEN'])],
        ['도킹 전장', '%.1f' % size[0], 'mm'],
        ['폭 × 높이', '%.0f × %.1f' % (size[1], size[2]), 'mm'],
        ['모듈 피치', '150', 'mm'],
        ['출력 체적', '%.1f' % (sum(q['volume_mm3'] for q in printed) / 1000), 'cm³ (3대 합)'],
        ['CAD 부품', str(len(meta_parts)), '개 · 표시 삼각형 %dk' % round(kept / 1000)],
        ['명목 검사', str(passes), '항목 PASS' + (' · 측정 %d' % sampled if sampled else '')],
        ['미해결', str(len(blockers)), '건 (아래 표)'],
    ]
    if cfg.get('servo_note'):
        stats.append(['서보', cfg['servo_note'][0], cfg['servo_note'][1]])
    surface = ('표면: 같은 해시의 STEP을 0.5mm 편차 허용으로 삼각화한 뒤 0.05mm(조밀 부품 0.30mm) 격자로 용접해 표시. '
               '간섭·동작 판정은 BRep 솔리드 검사 결과이며, 2단 구성은 3단 메시에서 배 모듈을 숨긴 화면이지 별도 2단 STEP 파일이 아닙니다.')
    if cfg.get('dock2'):
        surface = surface.replace('배 모듈을 숨긴 화면', '가슴 모듈을 숨기고 배를150mm 앞으로 옮긴 화면')
    out = dict(
        meta=dict(revision=idx['revision'], source_step_sha256=idx['source_step_sha256'],
                  rev_line=cfg['rev_line'], page_title=cfg['page_title'], sub=cfg['sub'],
                  banner=cfg['banner'], summary=cfg['summary'], summary_note=cfg['summary_note'],
                  stats=stats, checks=checks, blockers=blockers, surface_note=surface,
                  module_x={'HEAD': 0, 'CHEST': 150, 'ABDOMEN': 300}, module_ko=MODULE_KO,
                  motion=cfg['motion'], camera=cfg['camera'], guides=cfg['guides'],
                  preview=cfg.get('preview'), lidar=cfg.get('lidar'), dock2=cfg.get('dock2'),
                  blockers_note=cfg.get('blockers_note'),
                  lo=lo, scale=sc, parts=len(parts), source_triangles=src, packed_triangles=kept,
                  weld_grid_mm=dict(default=0.05, dense_parts=0.30),
                  note='Welded tessellation of the same STEP hash. Display only; audits use BRep solids.'),
        verts=base64.b64encode(bytes(verts)).decode(),
        idx16=base64.b64encode(bytes(idx16)).decode(),
        idx32=base64.b64encode(bytes(idx32)).decode(),
        parts=parts)
    d = O / 'viewer'
    d.mkdir(exist_ok=True)
    (d / 'geom.js').write_text('window.MASCOT=' + json.dumps(out, separators=(',', ':')) + ';\n')
    shutil.copyfile(HERE / 'viewer_template.html', d / 'index.html')
    print('%s: %d parts, %d of %d triangles, geom.js %.2f MB'
          % (idx['revision'], len(parts), kept, src, (d / 'geom.js').stat().st_size / 1e6))


if __name__ == '__main__':
    pack()
