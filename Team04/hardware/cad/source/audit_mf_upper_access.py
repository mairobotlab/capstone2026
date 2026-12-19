"""Supplementary nominal bare-roof insertion access above main sweep Z90."""
from pathlib import Path
import json
import prototype_mf_column_joint as J
import cadlib as B
from support_free import read


def main():
    own_sha = J.sha(Path(__file__))
    out = J.OUT
    rows = []
    for mod, offset in J.MODULES.items():
        source = J.CAD / 'cache' / (mod + '_upper_base.brep')
        assert J.sha(source) == J.ROOF_SHA[mod + '_upper_base']
        roof = read(mod + '_upper_base')
        top = B.bounds(roof)[5] + J.P['nut_thickness_mm'] + 1
        for xl, y in J.XY:
            x = offset + xl
            sweep = J.hexz(x, y, J.P['nut_across_flats_mm'], 90, top)
            staged = mod in ('HEAD', 'CHEST') and (xl, y) == (112, -53)
            if staged:
                sweep = B.move(B.rot(sweep, (x, y, 90), (0, 0, 1), 30), dy=0.3)
            v = J.volume_common(sweep, roof)
            assert v < J.EPS
            rows.append({'joint': f'{mod}_{xl}_{y}', 'z_range_mm': [90, top],
                         'intersection_mm3': v, 'staged_pose': staged,
                         'distance_mm': J.dist(sweep, roof)})
    # This reconstructed M4 nut cavity matches the stored roof planar faces:
    # x106.97..114.27, y northmost -55.975343, Z73.5..77, center110.62,-60.19.
    # This is a local rejected-design check, not a global structural wall audit.
    roof = read('HEAD_upper_base')
    m4_cavity = J.hexz(110.62, -60.19, 7.3, 73.5, 77)
    straight_relief = J.hexz(112, -53, 5.8, 69.3, 100)
    old_outer_north_y = -55.69
    cavity_north_y = B.bounds(m4_cavity)[4]
    risk = {'not_adopted': True, 'local_nominal_geometry_only': True,
            'straight_relief_removed_volume_mm3': J.volume_common(straight_relief, roof),
            'straight_relief_to_M4_cavity_distance_mm': J.dist(straight_relief, m4_cavity),
            'original_local_M4_cavity_tip_to_outer_north_face_mm': old_outer_north_y - cavity_north_y,
            'structural_strength_qualified': False,
            'M4_cavity_reconstruction': {'center_mm': [110.62, -60.19], 'across_flats_mm': 7.3, 'z_mm': [73.5, 77]}}
    crop = B.box(103, 122, -66, -44, 63, 82)
    head_local = B.common(read('HEAD_upper_base'), crop)
    chest_local = B.common(B.move(read('CHEST_upper_base'), dx=-150), crop)
    local_common = J.volume_common(head_local, chest_local)
    local_diff = B.volume(head_local) + B.volume(chest_local) - 2 * local_common
    assert abs(local_diff) < J.EPS
    coupon_equivalence = {'head_crop_mm': [103, -66, 63, 122, -44, 82],
                          'chest_translation_to_head_mm': [-150, 0, 0],
                          'original_crop_symmetric_difference_mm3': local_diff,
                          'same_candidate_joint_operation_at_both_sites': True,
                          'meaning': 'One local coupon geometry represents both special H/C locations; whole-roof contexts are separately checked.'}
    assert J.sha(Path(__file__)) == own_sha
    report = {'generator_sha256': own_sha, 'source_step_sha256': J.MASTER_SHA,
              'source_roof_cache_sha256': J.ROOF_SHA, 'manufacturing_release': False,
              'meaning': 'Completes specified bare-roof translation sweeps above Z90 using original roof; candidate changes all remain below Z69.3.',
              'rows': rows, 'rejected_straight_relief': risk, 'special_coupon_equivalence': coupon_equivalence}
    (out / 'upper-access-supplement.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({'checked': len(rows), 'failures': 0, 'risk': risk}, indent=2))


if __name__ == '__main__':
    main()
