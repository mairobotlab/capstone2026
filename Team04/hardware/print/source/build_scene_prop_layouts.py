"""One separate, single-colour plate for each two-cup lightweight scene prop."""
from pathlib import Path
import hashlib
import html
import json
import numpy as np
import build_arrival_layouts as layout

PRINT = Path(__file__).resolve().parents[1]
SOURCE = PRINT.parent / 'cad/prototypes/lightweight-scene-props'
OUT = PRINT / 'lightweight-scene-props'
COPIES = {'cargo_tier1': 2}                 # objects per plate when more than one (the user: two tier-1 boxes)


def main():
    manifest_path = SOURCE / 'manifest.json'
    digest = layout.sha(manifest_path)
    manifest = json.loads(manifest_path.read_text())
    hashes = {q['file']: q['sha256'] for q in manifest['files']}
    sources, plates = {}, []
    OUT.mkdir(parents=True, exist_ok=True)
    layout.OUT = OUT
    tallest = 0.
    for prop in manifest['props']:
        placements, copies = [], COPIES.get(prop['name'], 1)
        rows = -(-copies * len(prop['parts']) // 2)                 # two columns, centred on the bed
        y0 = (220. - (rows * 50. + (rows - 1) * 8.)) / 2
        for k, (c, part) in enumerate((c, part) for c in range(copies) for part in prop['parts']):
            path = SOURCE / part['stl']
            assert layout.sha(path) == hashes[part['stl']]
            name = prop['name'] + '_' + part['name'] + (f'_{c + 1}' if copies > 1 else '')
            triangles = layout.read_stl(path)
            check = layout.topology(triangles)
            assert check['watertight'] and check['consistent_winding']
            assert check['connected_boundary_components'] == 1 and check['nonmanifold_edges'] == 0
            dims = triangles.max(axis=(0, 1)) - triangles.min(axis=(0, 1))
            assert np.allclose(dims, part['print_dimensions_mm'], atol=1e-4)
            assert dims[2] <= 170.0001 and np.allclose(dims[:2], [50, 50])
            tallest = max(tallest, float(dims[2]))
            sources[name] = {'path': path, 'sha256': hashes[part['stl']], 'module': prop['name'],
                            'triangles': triangles, 'rotation': np.eye(3),
                            'orientation': 'Closed end (open sleeve: plain end) on bed; opening or collar up; source orientation retained.',
                            'already_oriented': True, 'input_topology': check,
                            'mesh_status': {'status': 'single_closed_boundary', 'mesh_defect_preserved': False},
                            'mesh_repaired': False, 'geometry_changed': True, 'size_mm': dims.tolist()}
            placements.append({'name': name, 'xy_mm': [56. + 58. * (k % 2), y0 + 58. * (k // 2)], 'rotate_z_90': False})
        plate = layout.write_plate(prop['name'].upper(), 1, 1, placements, sources)
        plate['required_filament_colour'] = prop['color']
        plate['assembled_outer_dimensions_mm'] = prop['outer_dimensions_mm']
        plates.append(plate)
    report = {'manufacturing_release': False, 'physical_fit_pass': False, 'sliced': False,
              'source_manifest_sha256': digest, 'generator_sha256': layout.sha(Path(__file__)),
              'layout_helper_sha256': layout.sha(Path(layout.__file__)),
              'parts': len(sources), 'plates': plates, 'scale': 1, 'plate_size_mm': [220, 220],
              'maximum_model_height_mm': round(tallest, 1), 'minimum_part_gap_mm': 8,
              'printer_profile': None, 'supports_generated': False, 'brim_generated': False,
              'colour_note': '3MF display colours are preview colours, not filament assignments. Each two-part plate must use its specified physical colour.'}
    (OUT / 'layout-checks.json').write_text(json.dumps(report, indent=2) + '\n')
    names = {'red': '빨강', 'yellow': '노랑', 'blue': '파랑', 'green': '초록'}
    cards = ''.join('<article><h2>' + html.escape(p['module']) + ' — ' + names[p['required_filament_colour']] + '</h2><p>조립 외곽 ' + ' × '.join(str(int(x)) for x in p['assembled_outer_dimensions_mm']) + ' mm</p><a href="' + p['file'] + '">3MF 다운로드</a><img src="' + p['preview'] + '" alt="Print layout"></article>' for p in plates)
    (OUT / 'Print-Preview.html').write_text('<!doctype html><html lang="ko"><meta charset="utf-8"><title>경량 화물·랜드마크</title><style>body{font:17px sans-serif;max-width:1100px;margin:30px auto;padding:0 20px}main{display:grid;grid-template-columns:1fr 1fr;gap:20px}img{width:100%}article{border:1px solid #ccc;padding:15px}</style><h1>경량 화물·랜드마크 — 색상별 시험 출력판</h1><p>같은 물체의 두 컵을 같은 지정 색으로 출력하세요. 화면의 메시 색은 필라멘트 지정이 아닙니다. 100%, 미슬라이싱, 가장 높은 조각 ' + format(tallest, 'g') + ' mm. 3단 가운데 관은 브림을 켭니다. <a href="README.md">조립 안내</a></p><main>' + cards + '</main></html>')
    (OUT / 'README.md').write_text(f'''# 경량 화물·랜드마크 — {len(sources)}개 조각 / 색상별 {len(plates)}판

[판별 미리보기·3MF](Print-Preview.html) · [CAD 및 조립 방법](../../cad/prototypes/lightweight-scene-props/README.md)

| 판 | 물체 | 조립 외곽(mm) | 조각 | 필라멘트 색 |
|---|---|---|---|---|
| 1단 | 상자 2개 | 50×50×110 | 컵 4 | 빨강 |
| 2단 | 상자 1개 | 50×50×215 | 컵 2 | 노랑 |
| 3단 | 상자 1개 | 50×50×320 | 아래 컵, 가운데 관, 위 컵 | 파랑 |
| 랜드마크 | 탑 1개 | 50×50×150 | 컵 2 | 초록 |

한 판의 조각은 모두 같은 지정색으로 출력합니다. 3MF 미리보기 색은 부품 구분용이며 필라멘트 색상 설정이 아닙니다. 더 필요하면 슬라이서에서 복제합니다.

220×220mm 기준 배율100%, 조각 사이 8mm, 가장 높은 조각 {tallest:g}mm. 닫힌 바닥이 베드에 놓이고 열린 끝이 위입니다. 3단 가운데 관은 위아래가 열린 관이라 끼움 턱이 위이고, 베드에 닿는 면이 1.2mm 벽뿐이므로 슬라이서에서 브림(5mm 정도)을 켭니다. 모든3MF를 다시 읽어 원본삼각형·부품수·체적·폐곡면·간격·베드범위를 확인했습니다. 프린터프로파일·서포트·브림은 넣지 않았고 슬라이싱하지 않았습니다. 벽1.2mm가 미리보기에서 연속되는지 확인하세요.

먼저 빨간1단 컵을 시험 출력하고 테이프 없이 가조립합니다. 맞으면 내부접합면에20×8×1mm EVA네 장을 붙입니다(3단은 이음이 둘이라 여덟 장). 접착제를 쓰면 접합면에 1mm 틈이 있으므로 틈을 메우는 에폭시류를 씁니다. 외곽에 테이프를 감아 규격을 키우지 않습니다. 자세한 위치·순서는CAD 안내를 따릅니다. 조립 STEP을 한 덩어리로 출력하지 마세요.

이 파일은 실물 접합·충격·강도·로봇 적재 시험 전의 후보입니다. 가볍게 설계했다는 사실만으로 구동 가능 하중을 확정하지 않습니다.
''')
    assert layout.sha(manifest_path) == digest
    assert all(layout.sha(q['path']) == q['sha256'] for q in sources.values())
    (OUT / 'manifest.json').write_text(json.dumps({'manufacturing_release': False, 'files': [
        {'file': p.name, 'sha256': layout.sha(p)} for p in sorted(OUT.iterdir())
        if p.is_file() and p.name != 'manifest.json']}, indent=2) + '\n')
    print(json.dumps({'parts': len(sources), 'plates': len(plates), 'tallest_mm': tallest, 'readback_pass': True, 'manufacturing_release': False}))


if __name__ == '__main__':
    main()
