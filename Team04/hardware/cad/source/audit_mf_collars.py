"""Nearest existing-part clearances for the 13 new nominal MF roof collars."""
import json
from pathlib import Path
import prototype_mf_column_joint as J
import cadlib as B
from support_free import read


def main():
    own_sha = J.sha(Path(__file__))
    assert J.sha(J.CAD / 'model-index.json') == J.INDEX_SHA
    index = json.loads((J.CAD / 'model-index.json').read_text())['parts']
    loaded, hashes, rows = {}, {}, []
    for mod, off in J.MODULES.items():
        for xl, y in J.XY:
            if (xl, y) == (5, -74) or (mod in ('HEAD', 'CHEST') and (xl, y) == (112, -53)):
                continue
            x = xl + off
            collar = B.cut(B.cylz(x, y, 68, J.P['collar_outer_diameter_mm']/2, J.P['collar_top_z_mm']-68),
                           J.hexz(x, y, J.P['hex_pocket_across_flats_mm'], 67, 70))
            box = B.bounds(collar)
            results = []
            for name, meta in index.items():
                if meta['module'] != mod or meta['role'] in ('structure_standoff', 'structure_upper_bolt', 'upper_base'):
                    continue
                if not J.overlap(box, meta['bounds_mm'], 5):
                    continue
                if name not in loaded:
                    loaded[name] = read(name)
                    hashes[name] = J.sha(J.CAD / 'cache' / (name + '.brep'))
                sh = loaded[name]
                distance = J.dist(collar, sh)
                volume = J.volume_common(collar, sh) if J.overlap(box, B.bounds(sh)) else 0.0
                assert volume < J.EPS
                results.append({'part': name, 'distance_mm': distance, 'intersection_mm3': volume})
            results.sort(key=lambda q: q['distance_mm'])
            rows.append({'joint': f'{mod}_{xl}_{y}', 'nearest_part_within_5mm_aabb_padding': results[0] if results else None,
                         'checked_nearby': results,
                         'all_other_index_bounds_excluded_by_5mm_per_axis_padding': True})
    assert len(rows) == 13
    assert J.sha(Path(__file__)) == own_sha
    assert all(J.sha(J.CAD / 'cache' / (n + '.brep')) == h for n, h in hashes.items())
    report = {'generator_sha256': own_sha, 'main_generator_sha256': J.sha(Path(J.__file__)),
              'source_index_sha256': J.INDEX_SHA, 'source_step_sha256': J.MASTER_SHA,
              'nominal_collar_OD_mm': 9, 'collar_z_mm': [68, 69.3],
              'rows': rows, 'source_cache_sha256': hashes, 'manufacturing_release': False,
              'scope': 'Added 13 collar rings versus unchanged baseline parts/reserves. Modified candidate parts require separate integration audit.'}
    (J.OUT/'collar-clearance-supplement.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({'collars': len(rows), 'nearest': min((q for r in rows for q in r['checked_nearby']), key=lambda q:q['distance_mm'])}, indent=2))


if __name__ == '__main__':
    main()
