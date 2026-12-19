"""Audit the six *printed-cap* interfaces without modifying CAD or print assets.

Run unpack_step.py first, then this script in the mascot environment.
This checks nominal bore alignment and M3 shank passages, not the unmeasured
bundled bracket, clamping preload, printed tolerances, or operating retention.
"""
from pathlib import Path
import gzip
import hashlib
import json
import math

from OCP.BRep import BRep_Builder
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepTools import BRepTools
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS, TopoDS_Shape

import cadlib as B

CAD = Path(__file__).resolve().parents[1]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_checked(name, index):
    shape = TopoDS_Shape()
    path = CAD / 'cache' / (name + '.brep')
    if not BRepTools.Read_s(shape, str(path), BRep_Builder()):
        raise RuntimeError(f'Cannot read {path}; run unpack_step.py first')
    ref = index['parts'][name]
    if not BRepCheck_Analyzer(shape).IsValid():
        raise RuntimeError(f'Invalid BREP: {name}')
    if max(abs(a - b) for a, b in zip(B.bounds(shape), ref['bounds_mm'])) > .001:
        raise RuntimeError(f'Cache bounds do not match source index: {name}')
    if abs(B.volume(shape) - ref['volume_mm3']) > max(.001, abs(ref['volume_mm3']) * 1e-6):
        raise RuntimeError(f'Cache volume does not match source index: {name}')
    return shape


def vertical_cylinders(shape):
    rows = []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face(explorer.Current())
        surface = BRepAdaptor_Surface(face)
        if surface.GetType() == GeomAbs_Cylinder:
            cylinder = surface.Cylinder()
            direction = cylinder.Axis().Direction()
            if abs(direction.Z()) > 1 - 1e-8:
                point = cylinder.Location()
                bb = B.bounds(face)
                rows.append(dict(x=point.X(), y=point.Y(), radius=cylinder.Radius(),
                                 z_min=bb[2], z_max=bb[5]))
        explorer.Next()
    return rows


def main():
    index = json.loads((CAD / 'model-index.json').read_text())
    source_sha = hashlib.sha256(gzip.decompress((CAD / 'MASCOT.step.gz').read_bytes())).hexdigest()
    if source_sha != index['source_step_sha256']:
        raise RuntimeError('STEP archive does not match model-index.json')
    if sha(CAD / 'MASCOT.step') != source_sha:
        raise RuntimeError('Unpacked STEP does not match source archive')
    manifest = json.loads((CAD / 'print-manifest.json').read_text())
    layouts = json.loads((CAD.parent / 'print/layout/layout-checks.json').read_text())
    if any(doc['source_step_sha256'] != source_sha for doc in (manifest, layouts)):
        raise RuntimeError('Print provenance does not match source STEP')
    stl_checks = [{"name": row['name'], "matches_manifest": sha(CAD / row['file']) == row['sha256']}
                  for row in manifest['files']]
    stl_hashes = {row['name']: sha(CAD / row['file']) for row in manifest['files']}
    plate_checks = [{"file": plate['file'],
                     "matches_layout_record": sha(CAD.parent / 'print' / plate['file']) == plate['sha256'],
                     "source_stls_match": all(stl_hashes[row['name']] == row['source_stl_sha256']
                                              for row in plate['rows'])}
                    for plate in layouts['modules']]
    rows = []
    for module, origin_x in [('HEAD', 0), ('CHEST', 150), ('ABDOMEN', 300)]:
        for side, rail_side in [(1, 'L'), (-1, 'R')]:
            cap_name = f'{module}_motor_cap_{side}'
            rail_name = f'{module}_lower_{rail_side}'
            cap = read_checked(cap_name, index)
            rail = read_checked(rail_name, index)
            cap_holes = vertical_cylinders(cap)
            rail_holes = vertical_cylinders(rail)
            unique = {(round(h['x'], 6), round(h['y'], 6), round(h['radius'], 6)): h
                      for h in cap_holes}
            if len(unique) != 2:
                raise RuntimeError(f'Expected two cap bores, got {len(unique)}: {cap_name}')
            holes = sorted(unique.values(), key=lambda h: h['x'])
            bores = []
            for hole in holes:
                axis_error = min(math.hypot(hole['x'] - other['x'], hole['y'] - other['y'])
                                 for other in rail_holes)
                mates = [h for h in rail_holes
                         if math.hypot(hole['x'] - h['x'], hole['y'] - h['y']) < 1e-5]
                z_min, z_max = B.bounds(rail)[2] - 1, B.bounds(cap)[5] + 1
                shank = B.cylz(hole['x'], hole['y'], z_min, 1.5, z_max - z_min)
                volumes = {name: B.common_volume(shank, shape)
                           for name, shape in [(cap_name, cap), (rail_name, rail)]}
                passed = (axis_error < 1e-5 and bool(mates)
                          and hole['radius'] >= 1.5
                          and all(h['radius'] >= 1.5 for h in mates)
                          and all(v is not None and v < .001 for v in volumes.values()))
                bores.append(dict(x_local_mm=round(hole['x'] - origin_x, 6),
                                  y_mm=round(hole['y'], 6),
                                  cap_diameter_mm=round(2 * hole['radius'], 6),
                                  lower_diameters_mm=sorted(set(round(2*h['radius'], 6) for h in mates)),
                                  axis_error_mm=round(axis_error, 8),
                                  M3_shank_overlap_mm3=volumes, nominal_pass=passed))
            rows.append(dict(module=module, side=rail_side, cap=cap_name, lower=rail_name,
                             hole_pitch_mm=round(math.hypot(holes[1]['x'] - holes[0]['x'],
                                                           holes[1]['y'] - holes[0]['y']), 6),
                             holes=bores, nominal_pass=all(b['nominal_pass'] for b in bores)))
    passed = (all(r['nominal_pass'] for r in rows)
              and all(r['matches_manifest'] for r in stl_checks)
              and all(r['matches_layout_record'] and r['source_stls_match'] for r in plate_checks))
    report = dict(source_step_sha256=source_sha, revision=index['revision'],
                  nominal_printed_cap_pass=passed, physical_test=False,
                  bundled_bracket_measured=False, manufacturing_release=False,
                  scope='Printed-cap CAD bore axes and nominal M3 shank passages; asset hashes only for STL/3MF. '
                        'Does not qualify the supplied white bracket, actual prints, clamping or motion.',
                  mounts=rows, stl_hash_checks=stl_checks, plate_hash_checks=plate_checks)
    target = CAD / 'verification/motor-mount-interface.json'
    target.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(dict(report=str(target), mounts=len(rows),
                          pitches_mm=[r['hole_pitch_mm'] for r in rows],
                          nominal_printed_cap_pass=passed, manufacturing_release=False)))
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
