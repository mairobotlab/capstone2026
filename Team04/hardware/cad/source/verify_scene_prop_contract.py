"""Independent scene-prop dimensions and aligned nominal cargo corridor checks.

No robot/prop source or production geometry is edited. The only output is the
contract-verification JSON beside the separately generated lightweight props.
"""
from pathlib import Path
import ast
import gzip
import hashlib
import json

import cadlib as B
from OCP.BRep import BRep_Builder
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepTools import BRepTools
from OCP.TopoDS import TopoDS_Shape

ROOT = Path(__file__).resolve().parents[3]
CAD = ROOT / 'hardware/cad'
CANDIDATE = CAD / 'prototypes/arrival-fit-candidate'
PROPS = CAD / 'prototypes/lightweight-scene-props'
EPS = 1e-3
GATE_ROLES = {'gate', 'gate_wheel', 'gate_horn_fastener'}
COLORS = {1: 'red', 2: 'yellow', 3: 'blue'}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def assignment(path, name):
    tree = ast.parse(path.read_text())
    node = next(n.value for n in tree.body if isinstance(n, ast.Assign)
                and any(isinstance(t, ast.Name) and t.id == name for t in n.targets))
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == 'dict':
        return {k.arg: ast.literal_eval(k.value) for k in node.keywords}
    return ast.literal_eval(node)


def read_brep(path):
    s = TopoDS_Shape()
    if not BRepTools.Read_s(s, str(path), BRep_Builder()) or not BRepCheck_Analyzer(s).IsValid():
        raise ValueError('Invalid BREP: ' + str(path))
    return s


def common_volume(a, b):
    value = B.common_volume(a, b)
    if value is None:
        raise RuntimeError('Boolean failure cannot be interpreted as clearance')
    return max(0., value)


def near(a, b, tolerance=1e-3):
    return all(max(a[i], b[i]) <= min(a[i + 3], b[i + 3]) + tolerance for i in range(3))


def main():
    script_sha = sha(Path(__file__))
    source_paths = {
        'simulation': ROOT / 'software/simulation/source/mascot_sim.py',
        'perception': ROOT / 'software/ros2/src/mascot_perception/mascot_perception/boxes.py',
        'load_skill': ROOT / 'software/ros2/src/mascot_skills/mascot_skills/load.py',
        'unload_skill': ROOT / 'software/ros2/src/mascot_skills/mascot_skills/unload.py',
        'spec': ROOT / 'software/simulation/docs/Box-Spec-KO.md',
        'legacy_cargo_audit_method': CAD / 'source/audit_r36.py',
        'index': CANDIDATE / 'model-index.json',
        'combined': CANDIDATE / 'combined-verification.json',
        'cache_provenance': CANDIDATE / 'baseline-cache-provenance.json',
        'candidate_manifest': CANDIDATE / 'manifest.json',
        'candidate_step_archive': CANDIDATE / 'MASCOT_ARRIVAL_CANDIDATE.step.gz',
        'prop_manifest': PROPS / 'manifest.json',
    }
    hashes = {str(p.relative_to(ROOT)): sha(p) for p in source_paths.values()}
    sizes = assignment(source_paths['simulation'], 'BOX_SIZES')
    tower = assignment(source_paths['simulation'], 'TOWER_SIZE')
    palette = assignment(source_paths['simulation'], 'PALETTE')
    lengths = assignment(source_paths['perception'], 'LENGTH')
    width = assignment(source_paths['perception'], 'WIDTH')
    load_lengths = assignment(source_paths['load_skill'], 'LENGTH')
    nominal_passage = assignment(source_paths['unload_skill'], 'PASSAGE')
    assert sizes == {1: (.110, .050, .050), 2: (.215, .050, .050), 3: (.320, .050, .050)}
    assert tower == (.050, .050, .150) and width == .050
    assert all(lengths[f'tier{tier}'] == load_lengths[tier] == size[0] for tier, size in sizes.items())
    assert lengths['tower'] == tower[2]
    index = json.loads(source_paths['index'].read_text())
    combined = json.loads(source_paths['combined'].read_text())
    cache_proof = json.loads(source_paths['cache_provenance'].read_text())
    candidate_files = {q['file']: q['sha256'] for q in json.loads(source_paths['candidate_manifest'].read_text())['files']}
    assert combined['pass_nominal_checks'] and combined['candidate_step_sha256'] == index['source_step_sha256']
    assert hashlib.sha256(gzip.decompress(source_paths['candidate_step_archive'].read_bytes())).hexdigest() == index['source_step_sha256']
    assert cache_proof['status'] == 'EXACT_MASTER_IMPORT_CACHE_MATCH'
    assert cache_proof['cache_sha256_before'] == cache_proof['cache_sha256_after'] == combined['baseline_cache_sha256']
    meta = index['parts']
    loaded = {}

    def load(name):
        if name in loaded:
            return loaded[name]
        q = meta[name]
        if q.get('inherited_R36J', False):
            path = CAD / 'cache' / (name + '.brep')
            expected = cache_proof['cache_sha256_before'][name]
        elif q['kind'] == 'PRINT':
            path = CANDIDATE / 'changed-brep' / (name + '.brep')
            expected = candidate_files[str(path.relative_to(CANDIDATE))]
        elif q.get('file') and q.get('arrival_fit_source'):
            path = CAD / 'prototypes' / q['arrival_fit_source'] / q['file']
            expected = combined['source_files'][str(path.relative_to(CAD))]
        else:
            raise ValueError('A potentially intersecting candidate part requires an explicit geometry input: ' + name)
        assert sha(path) == expected
        hashes[str(path.relative_to(ROOT))] = expected
        shape = read_brep(path)
        assert max(abs(a-b) for a,b in zip(B.bounds(shape), q['bounds_mm'])) < 1e-3
        loaded[name] = shape
        return shape

    def transformed(name, two, gates_open):
        q = meta[name]
        shape = load(name)
        if gates_open and q['role'] in GATE_ROLES:
            assert q['module'] in ('HEAD', 'ABDOMEN')
            x = 36.5 if q['module'] == 'HEAD' else 435
            shape = B.rot(shape, (x, 0, 60), (0, 1, 0), 90 if q['module'] == 'HEAD' else -90)
        if two and q['module'] == 'ABDOMEN':
            shape = B.move(shape, dx=-150)
        return shape

    def scene_boxes(two, gates_open=False, omit_gates=False):
        out = {}
        for name, q in meta.items():
            if two and q['module'] == 'CHEST':
                continue
            if omit_gates and q['role'] in GATE_ROLES:
                continue
            if gates_open and q['role'] in GATE_ROLES:
                box = B.bounds(transformed(name, two, True))
            else:
                box = list(q['bounds_mm'])
                if two and q['module'] == 'ABDOMEN':
                    box[0] -= 150; box[3] -= 150
            out[name] = box
        return out

    def test(envelope, two, gates_open=False, omit_gates=False):
        bounds = B.bounds(envelope)
        hits, reserve_hits, surface_contacts = [], [], []
        boxes = scene_boxes(two, gates_open, omit_gates)
        candidates = [n for n, box in boxes.items() if near(bounds, box)]
        for name in candidates:
            shape = transformed(name, two, gates_open)
            if meta[name]['solids']:
                value = common_volume(envelope, shape)
                if value > EPS:
                    (reserve_hits if meta[name]['kind'] == 'RESERVE' else hits).append({'part': name, 'volume_mm3': value})
            else:
                op = BRepExtrema_DistShapeShape(envelope, shape)
                if not op.IsDone() or op.Value() <= 1e-5:
                    surface_contacts.append(name)
        return {'physical_intersections': hits, 'design_reserve_intersections': reserve_hits,
                'unresolved_surface_contacts': surface_contacts, 'broad_phase_part_count': len(boxes),
                'exact_geometry_candidates': candidates,
                'clear': not (hits or reserve_hits or surface_contacts)}

    configurations = []
    for two in (False, True):
        label = 'H-A' if two else 'H-C-A'
        print('Checking actual closed-gate datums and aligned corridor:', label, flush=True)
        central = B.box(-50, 500, -25, 25, 0, 50)
        ends = {}
        for mod in ('HEAD', 'ABDOMEN'):
            clipped = []
            for name, q in meta.items():
                if q['module'] == mod and q['role'] in GATE_ROLES:
                    s = transformed(name, two, False)
                    if near(B.bounds(s), B.bounds(central)):
                        c = B.common(s, central)
                        if B.volume(c) > EPS:
                            clipped.append(B.bounds(c))
            assert clipped
            ends[mod] = max(b[3] for b in clipped) if mod == 'HEAD' else min(b[0] for b in clipped)
        available = ends['ABDOMEN'] - ends['HEAD']
        assert abs(available / 1000 - nominal_passage[2 if two else 3]) < 1e-6
        midpoint = (ends['HEAD'] + ends['ABDOMEN']) / 2
        combinations = [(1,), (2,), (3,), (1,1), (1,1,1), (2,1), (1,1,1,1), (2,2), (2,1,1), (3,1)]
        cases = []
        for tiers in combinations:
            total = sum(sizes[t][0] * 1000 for t in tiers)
            envelope = B.box(midpoint-total/2, midpoint+total/2, -25, 25, 0, 50)
            fit_length = total <= available
            check = test(envelope, two)
            if fit_length:
                assert check['clear'], (label, tiers, check)
            cases.append({'tiers': tiers, 'filled_conservative_span_mm': total,
                          'nominal_length_margin_mm': available-total,
                          'length_capacity_accepts': fit_length,
                          'static_closed_pose_accepts': fit_length and check['clear'], **check})
        sweep = B.box(-320, ends['ABDOMEN']+320, -25, 25, 0, 50)
        omitted = test(sweep, two, omit_gates=True)
        opened = test(sweep, two, gates_open=True)
        assert omitted['clear'] and opened['clear']
        configurations.append({'configuration': label, 'closed_gate_inner_x_mm': ends,
            'available_length_mm': available, 'aligned_capacity_cases': cases,
            'continuous_x_translation_envelope_mm': B.bounds(sweep),
            'legacy_gate_omitted_corridor': omitted,
            'actual_gates_fully_open_static_corridor': opened,
            'open_pose_deg': {'HEAD':90, 'ABDOMEN':-90}})

    manifest = json.loads(source_paths['prop_manifest'].read_text())
    for name, value in manifest['source_sha256'].items():
        assert sha(ROOT/name) == value
        hashes[name] = value
    prop_file_hashes = {q['file']:q['sha256'] for q in manifest['files']}
    props = manifest['props']
    assert len(props) == 4
    prop_checks = []
    skin_thickness = .01  # a geometry diagnostic only, not manufacturing tolerance
    for prop in props:
        tier = prop.get('tier')
        cargo = tier in sizes
        expected = [50.,50.,sizes[tier][0]*1000] if cargo else [50.,50.,150.]
        assert prop['outer_dimensions_mm'] == expected
        assert prop['color'].lower() == (COLORS[tier] if cargo else 'green')
        assert prop.get('measured_mass_g') is None
        path = PROPS / prop['assembled_brep']
        assert sha(path) == prop_file_hashes[prop['assembled_brep']]
        hashes[str(path.relative_to(ROOT))] = sha(path)
        shape = read_brep(path)
        assert B.n_solids(shape) == 1
        target_bounds = [0.,0.,0.,*expected]
        assert max(abs(a-b) for a,b in zip(B.bounds(shape),target_bounds)) < 1e-6
        outer = B.box(0,50,0,50,0,expected[2])
        outside = B.volume(shape)-common_volume(shape,outer)
        assert abs(outside) < EPS
        skin = B.cut(outer,B.box(skin_thickness,50-skin_thickness,skin_thickness,50-skin_thickness,skin_thickness,expected[2]-skin_thickness))
        allowed_recesses = []
        if not cargo:
            # Deliberate, bounded floor-tape recesses; side/top appearance stays
            # a 50x50x150 cuboid. These are not open holes into the cavity.
            for x in (5,33):
                for y in (5,33):
                    pocket = B.box(x,x+12,y,y+12,0,1)
                    skin = B.cut(skin,pocket)
                    allowed_recesses.append([x,y,0,x+12,y+12,1])
            assert prop.get('base_tape_recesses_bounds_mm') == allowed_recesses, 'The four intentional recesses must be declared exactly.'
        missing_skin = B.volume(skin)-common_volume(skin,shape)
        assert abs(missing_skin) < EPS, (prop['name'],missing_skin)
        prop_checks.append({'name':prop['name'],'tier':tier,'outer_dimensions_mm':expected,'color':prop['color'],
            'assembled_material_valid_single_solid':True,'outside_envelope_mm3':outside,
            'outer_skin_probe_thickness_mm':skin_thickness,'missing_required_outer_skin_mm3':missing_skin,
            'declared_base_recess_exceptions_mm':allowed_recesses,
            'measured_mass_g':None,'maximum_qualified_mass_g':None,
            'lying_envelope_for_robot_check_mm': [expected[2],50,50] if cargo else None})
    assert {p['tier'] for p in prop_checks if p['tier'] in sizes} == {1,2,3}
    assert sha(Path(__file__)) == script_sha
    changed_inputs = [name for name,value in hashes.items() if sha(ROOT/name) != value]
    assert not changed_inputs, ('Input files changed during verification', changed_inputs)
    report = {'generator_sha256':script_sha,'source_files_sha256':hashes,
        'candidate_step_sha256':index['source_step_sha256'], 'source_config_literal_reads':{'BOX_SIZES_m':sizes,'TOWER_SIZE_m':tower,'PALETTE_RGBA':palette,'perception_lengths_m':lengths,'perception_width_m':width,'load_skill_lengths_m':load_lengths},
        'property_checks':prop_checks,'robot_configuration_checks':configurations,
        'pass_nominal_prop_and_aligned_static_contract':True,
        'physical_fit_pass':False,'manufacturing_release':False,'measured_mass_g':None,'maximum_qualified_cargo_mass_g':None,
        'scope':'Exact outer dimensions/colors versus current simulation, perception and load-skill literals; hash-bound current CAD aligned filled-box envelopes and static fully-open gate corridor. Straight x translation is covered by the filled sweep at fixed Y and Z; yaw, tilt, deformation, friction and dynamics are not covered.',
        'limitations':['Tier is one rigid object with length110/215/320, not stacked110mm blocks. Printing seams must retain the prescribed assembled exterior.',
            'No initial upright tipping, gate-opening transition, impact, pushing force, friction, payload or load-retention test was performed.',
            'Standing box/tower scan-plane coverage is unknown for actual C1 units; nominal camera geometry and colours do not certify real detection.',
            'Tower is a fixed object in simulation; actual adhesion, sliding and tipping stability are unqualified.',
            'Unknown measured mass is null, not zero. Simulation mass distributions are not hardware payload ratings.',
            'The legacy cargo audit used110/220/330mm lengths. Its result was not substituted for these actual110/215/320mm checks.']}
    PROPS.mkdir(parents=True,exist_ok=True)
    (PROPS/'contract-verification.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({'props':len(props),'configurations':len(configurations),'pass':True,'physical_fit_pass':False},indent=2))


if __name__ == '__main__':
    main()
