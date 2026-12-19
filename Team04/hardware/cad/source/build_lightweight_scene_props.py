"""Lightweight, two-cup scene-prop trials; millimetres, no robot CAD changes.

Each cup prints on its closed end, open side up. A 10 mm internal lap and
nominal 1 mm EVA pads join the ends without enlarging the external dimensions.
All fit/adhesive/impact/load properties remain unqualified.
"""
from pathlib import Path
import ast
import hashlib
import json
import math
import struct

import numpy as np
import trimesh
import cadlib as B
from step_io import read_parts
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.StlAPI import StlAPI_Writer
from OCP.TopAbs import TopAbs_SHELL
from OCP.TopExp import TopExp_Explorer

CAD = Path(__file__).resolve().parents[1]
ROOT = CAD.parents[1]
OUT = CAD / "prototypes/lightweight-scene-props"
WALL = 1.2
LAP = 10.0
EVA_GAP = 1.0
GUIDE_GAP = .2
EPS = 1e-5
SPECS = [("cargo_tier1", 1, 110., "red"), ("cargo_tier2", 2, 215., "yellow"),
         ("cargo_tier3", 3, 320., "blue"), ("landmark", None, 150., "green")]
COLORS = {"red": "#cc1414", "yellow": "#f2cc14", "blue": "#1440cc", "green": "#198c33"}
SPLIT = {"cargo_tier3": (110., 100., 110.)}     # body lengths: prints 120 / 110 / 110 mm (bottom and sleeve add the lap)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def unify(shape):
    op = ShapeUpgrade_UnifySameDomain(shape, True, True, True)
    op.Build()
    return op.Shape()


def shell_count(shape):
    count, ex = 0, TopExp_Explorer(shape, TopAbs_SHELL)
    while ex.More():
        count += 1
        ex.Next()
    return count


def cup(height, floor=WALL):
    return B.cut(B.box(0, 50, 0, 50, 0, height),
                 B.box(WALL, 50-WALL, WALL, 50-WALL, floor, height+1))


def male_cup(height, floor=WALL):
    result = cup(height, floor)
    # Four 45 degree inner transitions support the recessed lap from below.
    # The collar's outside is 1 mm away from the mating cup's inner wall.
    outer = WALL + EVA_GAP
    inner = outer + WALL
    rise = inner - WALL
    left = B.prism_xz([(WALL, height-rise), (inner, height), (WALL, height)], WALL, 50-WALL)
    right = B.prism_xz([(50-WALL, height-rise), (50-WALL, height), (50-inner, height)], WALL, 50-WALL)
    bottom = B.prism([(WALL, WALL, height-rise), (WALL, inner, height), (WALL, WALL, height)], (50-2*WALL, 0, 0))
    top = B.prism([(WALL, 50-WALL, height-rise), (WALL, 50-WALL, height), (WALL, 50-inner, height)], (50-2*WALL, 0, 0))
    collar = B.cut(B.box(outer, 50-outer, outer, 50-outer, height, height+LAP),
                   B.box(inner, 50-inner, inner, 50-inner, height-1, height+LAP+1))
    guides = []
    near = WALL + GUIDE_GAP
    for x0, x1 in ((near, 6.2), (43.8, 50-near)):
        for y0, y1 in ((near, 6.2), (43.8, 50-near)):
            guide = B.cut(B.box(x0, x1, y0, y1, height, height+LAP),
                          B.box(inner, 50-inner, inner, 50-inner, height-1, height+LAP+1))
            guides.append(guide)
    return unify(B.fuse(result, left, right, bottom, top, collar, *guides))


def shift(z):
    m = np.eye(4)
    m[2, 3] = z
    return m


def flip(length):
    """The female/top cup turned over onto the joint: closed end at z = length."""
    return np.array([[1., 0, 0, 0], [0, -1, 0, 50], [0, 0, -1, length], [0, 0, 0, 1]])


def assembled_female(shape, length):
    return B.move(B.rot(shape, (0, 0, 0), (1, 0, 0), 180), dy=50, dz=length)


def export_stl(shape, path):
    BRepMesh_IncrementalMesh(shape, .03, False, .1, False).Perform()
    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    if not writer.Write(shape, str(path)):
        raise RuntimeError("STL write failed")
    raw = path.read_bytes()
    n = struct.unpack_from("<I", raw, 80)[0]
    points = np.array([struct.unpack_from("<12fH", raw, 84+50*i)[3:12] for i in range(n)]).reshape(-1, 3)
    vertices, ids = np.unique(points, axis=0, return_inverse=True)
    mesh = trimesh.Trimesh(vertices=vertices, faces=ids.reshape(-1, 3), process=False)
    if not (mesh.is_watertight and mesh.is_winding_consistent and len(mesh.split()) == 1 and mesh.volume > 0):
        raise ValueError("Invalid raw exported cup mesh: " + str(path))
    error = abs(mesh.volume-B.volume(shape))/B.volume(shape)
    if error > 1e-5:
        raise ValueError("STL volume differs from exact planar BREP")
    return mesh, {"watertight": True, "consistent_winding": True, "connected_material_components": 1,
                  "triangles": n, "relative_volume_error": error,
                  "bounds_mm": mesh.bounds.flatten().tolist(), "volume_mm3": float(mesh.volume)}


def preview(meshes):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import to_rgb
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    def shaded_collection(triangles, color):
        triangles = np.asarray(triangles)
        normals = np.cross(triangles[:,1]-triangles[:,0], triangles[:,2]-triangles[:,0])
        normals /= np.linalg.norm(normals, axis=1)[:,None]
        light = np.array([-.4,-.6,.8]); light /= np.linalg.norm(light)
        brightness = .55+.45*np.maximum(normals @ light, 0)
        facecolors = brightness[:,None]*np.asarray(to_rgb(COLORS[color]))
        return Poly3DCollection(triangles, facecolors=facecolors, edgecolors="none")
    fig = plt.figure(figsize=(13, 6))
    ax = fig.add_subplot(121, projection="3d")
    for i, (name, _, length, color) in enumerate(SPECS):
        # Simple outer envelopes deliberately omit hidden thin-wall faces:
        # matplotlib's painter sort cannot reliably render nested thin shells.
        envelope = trimesh.creation.box([50,50,length])
        envelope.vertices += [i*80+25,25,length/2]
        ax.add_collection3d(shaded_collection(envelope.triangles, color))
    ax.set(xlim=(-10, 300), ylim=(-15, 65), zlim=(0, 330), title="Nominal outer envelopes (simplified)")
    ax.set_box_aspect((310, 80, 330)); ax.view_init(18, -65); ax.set_axis_off()
    ax.text2D(.02,.025,"Tier1 red110 | Tier2 yellow215 | Tier3 blue320 | Landmark green150 mm\nAll cross-sections:50 x50 mm", transform=ax.transAxes, fontsize=8)
    ax2 = fig.add_subplot(122)
    for part in ("male", "female"):
        m = meshes["cargo_tier1"][part].copy()
        if part == "female":
            m.vertices = m.vertices*[1,-1,-1]+[0,50,134]
        section = m.section(plane_origin=[0,25,0], plane_normal=[0,1,0])
        for polygon in section.discrete:
            ax2.fill(polygon[:,0], polygon[:,2], facecolor=COLORS["red"], edgecolor="#850000", linewidth=.5)
    ax2.set(xlim=(-5,75), ylim=(-5,140), xlabel="X (mm)", ylabel="Z (mm)", title="Actual STL centre section; female raised 24 mm")
    ax2.set_aspect("equal"); ax2.grid(alpha=.15)
    ax2.annotate("1.2 mm wall", xy=(1.2,30), xytext=(16,29), arrowprops={"arrowstyle":"->"}, fontsize=8)
    ax2.annotate("10 mm lap", xy=(3.4,61), xytext=(16,63), arrowprops={"arrowstyle":"->"}, fontsize=8)
    ax2.text(17,43,"Empty interior", fontsize=8)
    fig.suptitle("Lightweight scene props - fit and adhesive trials, NOT a manufacturing release", fontsize=11)
    fig.tight_layout(); fig.savefig(OUT / "preview.png", dpi=180); plt.close(fig)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    for folder in ("stl", "brep", "step"):
        (OUT / folder).mkdir(exist_ok=True)
    sim = ROOT / "software/simulation/source/mascot_sim.py"
    spec = ROOT / "software/simulation/docs/Box-Spec-KO.md"
    source_files = [Path(__file__), CAD / "source/cadlib.py", sim, spec]
    hashes = {str(path.relative_to(ROOT)): sha(path) for path in source_files}
    assignments = {target.id: node.value for node in ast.parse(sim.read_text()).body if isinstance(node, ast.Assign)
                   for target in node.targets if isinstance(target, ast.Name)}
    if ast.literal_eval(assignments["BOX_SIZES"]) != {1: (.110, .050, .050), 2: (.215, .050, .050), 3: (.320, .050, .050)}:
        raise ValueError("Software cargo contract changed")
    if ast.literal_eval(assignments["TOWER_SIZE"]) != (.05, .05, .15):
        raise ValueError("Software landmark contract changed")
    palette = {kw.arg: ast.literal_eval(kw.value) for kw in assignments["PALETTE"].keywords}
    assert palette == dict(tier1=(.80,.08,.08,1), tier2=(.95,.80,.08,1), tier3=(.08,.25,.80,1), tower=(.10,.55,.20,1))
    props, meshes, files = [], {}, []
    for name, tier, length, color in SPECS:
        print("Building", name, flush=True)
        if name in SPLIT:                    # three pieces: bottom cup, open sleeve (collar up), top cup
            h1, h2, h3 = SPLIT[name]
            assert abs(h1 + h2 + h3 - length) < EPS
            bottom, middle, top = male_cup(h1), male_cup(h2, -1.0), unify(cup(h3))
            pieces = [("bottom", bottom, bottom, np.eye(4)), ("middle", middle, B.move(middle, dz=h1), shift(h1)),
                      ("top", top, assembled_female(top, length), flip(length))]
            joints, recesses = [h1, h1 + h2], []
        else:
            height = length/2
            male = male_cup(height, 2.4 if tier is None else WALL)
            recesses = []
            if tier is None:
                for x in (5., 33.):
                    for y in (5., 33.):
                        recesses.append([x, y, 0., x+12, y+12, 1.])
                        male = B.cut(male, B.box(x, x+12, y, y+12, 0, 1))
                male = unify(male)
            female = unify(cup(height))
            pieces = [("male", male, male, np.eye(4)), ("female", female, assembled_female(female, length), flip(length))]
            joints = [height]
        overlaps = []
        for i, (a, _, wa, _) in enumerate(pieces):
            for b, _, wb, _ in pieces[i+1:]:
                v = B.common_volume(wa, wb)
                if v is None or abs(v) > EPS:
                    raise ValueError(f"{a} and {b} overlap in assembled pose")
                overlaps.append(v)
        fused = unify(B.fuse(*[w for _, _, w, _ in pieces]))
        bounds = B.bounds(fused)
        if max(abs(a-b) for a,b in zip(bounds,[0,0,0,50,50,length])) > EPS:
            raise ValueError("Assembled exterior dimensions differ")
        if not (BRepCheck_Analyzer(fused).IsValid() and B.n_solids(fused)==1 and shell_count(fused)==2):
            raise ValueError("Assembled material or closed inner cavity invalid")
        envelope = B.box(0, 50, 0, 50, 0, length)
        if B.volume(B.cut(fused, envelope)) > EPS:
            raise ValueError("Material protrudes beyond external contract")
        tape = [pad for z in joints for pad in (
                B.box(1.2, 2.2, 15, 35, z+1, z+9), B.box(47.8, 48.8, 15, 35, z+1, z+9),
                B.box(15, 35, 1.2, 2.2, z+1, z+9), B.box(15, 35, 47.8, 48.8, z+1, z+9))]
        tape_overlaps = []
        for pad in tape:
            v = B.common_volume(pad, fused)
            if v is None or abs(v) > EPS:
                raise ValueError("Nominal EVA pad overlaps printed material")
            tape_overlaps.append(v)
        parts, meshes[name] = [], {}
        for part, shape, _, transform in pieces:
            if not (BRepCheck_Analyzer(shape).IsValid() and B.n_solids(shape)==1 and shell_count(shape)==1):
                raise ValueError("Cup is not a valid connected solid")
            brep = Path("brep") / f"{name}_{part}.brep"
            stl = Path("stl") / f"{name}_{part}_open_up.stl"
            assert BRepTools.Write_s(shape, str(OUT/brep))
            mesh, check = export_stl(shape, OUT/stl)
            meshes[name][part] = mesh
            dimensions = np.array(B.bounds(shape)[3:])-np.array(B.bounds(shape)[:3])
            assert dimensions[0] <= 220 and dimensions[1] <= 220 and dimensions[2] <= 170+EPS
            parts.append({"name": part, "stl": stl.as_posix(), "brep": brep.as_posix(),
                          "print_dimensions_mm": dimensions.tolist(), "assembly_transform": transform.tolist(),
                          "print_orientation": ("Plain socket end on bed at Z0; collar up; open at both ends" if part == "middle"
                                                else "Closed end on bed atZ0; open end up; no rotation required"),
                          "cad_volume_mm3": B.volume(shape), "mesh_check": check})
            files.extend([brep, stl])
        assembled_brep = Path("brep") / f"{name}_assembled.brep"
        assert BRepTools.Write_s(fused, str(OUT/assembled_brep))
        step = Path("step") / f"{name}_assembly.step"
        expected = {f"{name}_{part}": w for part, _, w, _ in pieces}
        B.export_step(OUT/step, expected, name.upper()+"_LIGHTWEIGHT_TRIAL")
        readback = read_parts(OUT/step)
        assert len(readback)==len(pieces) and all(part["valid"] for part in readback)
        for part in readback:
            assert max(abs(a-b) for a,b in zip(part["bounds"],B.bounds(expected[part["name"]]))) < EPS
            assert abs(part["volume"]-B.volume(expected[part["name"]])) < .001
        files.extend([assembled_brep, step])
        props.append({"name": name, "tier": tier, "outer_dimensions_mm": [50,50,length], "color": color,
                      "assembled_step": step.as_posix(), "assembled_brep": assembled_brep.as_posix(), "parts": parts,
                      "joint_z_mm": joints,
                      "wall_thickness_mm": WALL, "male_floor_thickness_mm": 2.4 if tier is None else WALL,
                      "female_floor_thickness_mm": WALL, "lap_length_mm": LAP, "lap_wall_thickness_mm": WALL,
                      "guide_clearance_per_side_mm": GUIDE_GAP, "tape_gap_mm": EVA_GAP,
                      "lap_tape_cut_sizes_mm": [[20,8,1]]*4*len(joints), "base_tape_recesses_bounds_mm": recesses,
                      "base_tape_cut_sizes_mm": [[12,12,1]]*4 if tier is None else [],
                      "assembled_material_solids": 1, "assembled_boundary_shells": 2,
                      "cup_common_volume_mm3": max(overlaps, key=abs), "tape_pad_common_volumes_mm3": tape_overlaps,
                      "closed_internal_cavity": True, "cad_polymer_volume_mm3": B.volume(fused),
                      "solid_cuboid_volume_mm3": 50*50*length,
                      "polymer_fraction_of_solid_cuboid": B.volume(fused)/(50*50*length),
                      "measured_mass_g": None, "density_based_mass_estimate_g": None,
                      "step_roundtrip_valid": True, "manufacturing_release": False, "physical_fit_pass": False})
    preview(meshes); files.append(Path("preview.png"))
    text = """# 경량 화물·랜드마크 출력 시험안

박스 **1단=빨강50×50×110, 2단=노랑50×50×215, 3단=파랑50×50×320mm**, 랜드마크는 **초록50×50×150mm**입니다. ‘단’은 길이 등급이며 층층이 쌓는 구조가 아닙니다. 소프트웨어의 현재 치수·색 규격을 따릅니다. STL 자체에는 색이 없으므로 지정한 단색 필라멘트로 두 부품을 같은 색으로 출력하세요.

각 물체는 `male`/`female` 컵 한 개씩입니다. 3단만 세 조각입니다: 아래 컵(`bottom`, 출력 높이 120 mm), 위아래가 열린 가운데 관(`middle`, 110 mm, 꼭지 쪽이 위), 위 컵(`top`, 110 mm). 가운데 관은 베드에 닿는 면이 1.2 mm 벽뿐이므로 슬라이서에서 브림(5 mm 정도)을 켭니다. `stl/*_open_up.stl`은 이미 출력 방향입니다. 닫힌 바닥을 베드에 놓고 개구부를 위로 출력합니다. 가장 높은 조각은 3단 아래 컵 120 mm입니다(2단 male 117.5 mm). 벽·화물 바닥은1.2mm, 내부는 비어 있습니다. 사각 천장을 브리지로 덮지 않습니다. 45° 내부 전이는 실제 필라멘트/슬라이서에서 확인해야 하며 자동으로 support-free 합격한 것은 아닙니다. 모델의 빈 내부에 인필을 채우지 마세요. 벽이 슬라이서에서 끊기지 않는지 미리보기로 확인하세요.

1. 테이프 없이 짧은1단부터 시험 출력·가조립합니다. male의10mm 내부 lap을 female 개구부로 넣고, 바깥쪽 끝단끼리 맞닿게 합니다. 틈새를 억지로 눌러 맞추지 마세요.
2. 맞춤이 확인되면 보유한 nominal1mm EVA 양면테이프를 **20×8mm 네 장**으로 잘라 male lap의 각 면 중앙에 붙입니다. 모서리 guide와 윗끝/아랫끝을 피해 길이방향1mm씩 남깁니다. 이 면에만1mm 설계간격이 있습니다. 모서리 guide의 각면0.2mm는 검증 전 시험여유입니다.
3. 마지막 삽입 직전에 보호지를 벗기고 두 컵을 평행하게 맞춰10mm를 삽입합니다. 3단은 아래 컵 → 가운데 관, 가운데 관 → 위 컵 순서로 같은 방법을 두 번 합니다. 테이프 대신 접착제를 쓰면 lap 면에 1 mm 틈이 있으므로 틈을 메우는 에폭시류를 씁니다(순간접착제는 이 틈에서 약함). 테이프가 먼저 달라붙거나 말리면 중단해 다시 붙이세요. 바깥 테이프 감기는 외곽 치수를 바꾸므로 이 설계 조립법에 포함되지 않습니다. 접착/압축/유지력은 실물 시험이 필요합니다.
4. 랜드마크는 male이 바닥입니다. 바닥2.4mm 안쪽에12×12×1mm 테이프 홈 네 개가 있습니다. nominal1mm 테이프를 넣으면 CAD상 바닥과 같은 높이입니다. 실제 압축 후 테이프가 바닥에 닿지 않을 수 있으므로 접촉·고정을 확인하세요. 시뮬레이션의 ‘고정 랜드마크’가 이 접착 구조의 실물 고정을 보증하지 않습니다.

STEP은 조립 상태의 두 부품이고, assembled BREP는 명목 조립 위치에서 합친 폐쇄 중공 형상입니다. 출력은 반드시 개별 컵 STL을 사용합니다. 조립 STEP의두 부품을 통째로 출력하지 마세요.

manifest의 부피는 CAD가 계산한 플라스틱 형상 부피입니다. 질량은 측정하지 않았으며 필라멘트 밀도도 가정하지 않았습니다. 밀도ρ[g/cm³]를 알면 이론 질량은 `CAD부피[mm³] × ρ /1000`이며 테이프·실제 슬라이서 압출량은 별도입니다. 3단의 긴 얇은 벽, 넘어뜨릴 때의 충격, 연결부 분리, 라이다/카메라 검출과 적재 동작은 아직 합격 판정하지 않았습니다. **manufacturing_release=false, physical_fit_pass=false**입니다.
"""
    (OUT/"README.md").write_text(text); files.append(Path("README.md"))
    for relative, expected in hashes.items():
        if sha(ROOT/relative) != expected:
            raise ValueError("Input changed during build")
    manifest = {"units": "mm", "source_sha256": hashes, "manufacturing_release": False,
                "physical_fit_pass": False, "print_support_qualification": False, "props": props,
                "scope": "Lightweight empty scene props only; original robot CAD and print packages untouched. Actual material, tape retention, impact, mass and robot interaction unqualified.",
                "files": [{"file": path.as_posix(), "sha256": sha(OUT/path)} for path in sorted(files)]}
    (OUT/"manifest.json").write_text(json.dumps(manifest, indent=2)+"\n")
    print(json.dumps({"props":len(props),"print_files":sum(len(p["parts"]) for p in props),"nominal_checks_pass":True,
                      "polymer_volumes_mm3":{p["name"]:p["cad_polymer_volume_mm3"] for p in props}}), flush=True)


if __name__ == "__main__":
    main()
