"""Compare the archived open-surface motor reference to R36J assembly solids.

This is a reference-surface contact audit, never a motor solid-volume or release
test. Run with the mascot Python environment; no CAD/BOM/STL files are changed.
The explicit inputs and hashes deliberately prevent silently auditing a different
supplier download or master revision. Re-review the placement before changing
those hashes for another revision.
"""

from collections import Counter
from pathlib import Path
import argparse
import gzip
import hashlib
import json
import sys
import tempfile

HARDWARE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(HARDWARE / "cad/source"))
import cadlib as B
from step_io import read_parts
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_FACE, TopAbs_SHELL, TopAbs_IN, TopAbs_OUT
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Pnt2d

MASTER_SHA = "a981a0133f095adbbbda7b63b49c813b758cbc05c84323756cb8e1839a5234f7"
SUPPLIER_SHA = "e2de889966883c48c9243ea84fd30a48f6b0aa944788f0d66fbca97c138e2215"
SUPPLIER = HARDWARE / "parts/research/DCGM-N20-12V-EN-200RPM-3D/DCGM-N20-12V-EN-200RPM/GM12-N20-BBR-298-10D.STEP"
TOL = 1e-7
SAMPLE_FRACTIONS = (0.2, 0.5, 0.8)


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def axis_gap(a, b):
    """Conservative separation lower bound; zero means overlapping AABBs."""
    return max(0.0, *(max(a[i], b[i]) - min(a[i + 3], b[i + 3]) for i in range(3)))


def shells(shape):
    out = []
    explorer = TopExp_Explorer(shape, TopAbs_SHELL)
    while explorer.More():
        out.append(explorer.Current())
        explorer.Next()
    return out


def common_surface_details(surface, solid):
    """Compute common *surface area*, then classify finite exact-surface samples.

    IN establishes a reference surface lies inside the other solid at that point.
    ON records boundary contact. Neither area nor sample count is collision
    volume. Finite sampling cannot prove that no unsampled intrusion exists.
    """
    operation = BRepAlgoAPI_Common(surface, solid)
    operation.SetRunParallel(False)
    operation.Build()
    if not operation.IsDone():
        raise RuntimeError("Surface/solid Common failed")
    common = operation.Shape()
    properties = GProp_GProps()
    BRepGProp.SurfaceProperties_s(common, properties)
    classifier = BRepClass3d_SolidClassifier(solid)
    boundary = shells(solid)
    all_samples, face_rows = [], []
    explorer = TopExp_Explorer(common, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face(explorer.Current())
        adaptor = BRepAdaptor_Surface(face)
        face_properties = GProp_GProps()
        BRepGProp.SurfaceProperties_s(face, face_properties)
        samples = []
        for fu in SAMPLE_FRACTIONS:
            for fv in SAMPLE_FRACTIONS:
                u = adaptor.FirstUParameter() + fu * (adaptor.LastUParameter() - adaptor.FirstUParameter())
                v = adaptor.FirstVParameter() + fv * (adaptor.LastVParameter() - adaptor.FirstVParameter())
                if BRepClass_FaceClassifier(face, gp_Pnt2d(u, v), TOL).State() == TopAbs_OUT:
                    continue
                point = adaptor.Value(u, v)
                classifier.Perform(point, TOL)
                state = classifier.State()
                row = {"point_mm": list(point.Coord()), "state": str(state)}
                if state == TopAbs_IN:
                    vertex = BRepBuilderAPI_MakeVertex(point).Vertex()
                    distances = [BRepExtrema_DistShapeShape(vertex, shell) for shell in boundary]
                    if not distances or not all(distance.IsDone() for distance in distances):
                        raise RuntimeError("Point-to-boundary distance failed")
                    row["depth_to_solid_boundary_mm"] = min(distance.Value() for distance in distances)
                samples.append(row)
        face_rows.append({"surface_type": str(adaptor.GetType()), "bounds_mm": B.bounds(face),
                          "area_mm2": face_properties.Mass(), "samples": samples})
        all_samples.extend(samples)
        explorer.Next()
    return {"common_surface_area_mm2": properties.Mass(),
            "common_bounds_mm": B.bounds(common) if face_rows else None,
            "common_face_count": len(face_rows),
            "sample_states": dict(Counter(sample["state"] for sample in all_samples)),
            "max_sampled_depth_mm": max((sample["depth_to_solid_boundary_mm"]
                                         for sample in all_samples
                                         if "depth_to_solid_boundary_mm" in sample), default=None),
            "common_faces": face_rows}


def placed_motor(raw, module_x, side):
    # Same transform as check_motor_supplier.py. Shaft axis -> x75/z30;
    # gearbox front source y24.13 -> baseline y95; D flat -> +z.
    shape = B.move(B.rot(raw, (0, 0, 0), (0, 1, 0), 180),
                   74.99970347557866, 70.87, 30.00021885031502)
    if side < 0:
        shape = B.rot(shape, (75, 0, 30), (0, 0, 1), 180)
    return B.move(shape, module_x, 0, 0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--supplier-step", type=Path, default=SUPPLIER)
    parser.add_argument("--master-gzip", type=Path, default=HARDWARE / "cad/MASCOT.step.gz")
    parser.add_argument("--index", type=Path, default=HARDWARE / "cad/model-index.json")
    parser.add_argument("--output", type=Path,
                        default=HARDWARE / "parts/research/20261106/motor-supplier-surface-audit.json")
    args = parser.parse_args()
    index = json.loads(args.index.read_text())
    master_bytes = gzip.decompress(args.master_gzip.read_bytes())
    if sha256(master_bytes) != MASTER_SHA or index["source_step_sha256"] != MASTER_SHA:
        raise ValueError("Master or index hash changed; re-review the motor placement")
    if sha256(args.supplier_step.read_bytes()) != SUPPLIER_SHA:
        raise ValueError("Supplier STEP differs from the explicitly reviewed surface model")
    supplier_parts = read_parts(args.supplier_step)
    if len(supplier_parts) != 1:
        raise ValueError("Expected one supplier surface product")
    raw = supplier_parts[0]["shape"]
    if B.n_solids(raw) != 0:
        raise ValueError("Supplier topology changed; expected zero solids")
    # Read the hashed master itself, avoiding any stale BREP cache assumption.
    with tempfile.TemporaryDirectory(prefix="mascot-motor-surface-") as directory:
        master = Path(directory) / "MASCOT.step"
        master.write_bytes(master_bytes)
        parts = {part["name"]: part for part in read_parts(master)}
    if set(parts) != set(index["parts"]):
        raise ValueError("Master part names do not match the index")
    for name, part in parts.items():
        if max(abs(a - b) for a, b in zip(part["bounds"], index["parts"][name]["bounds_mm"])) > 1e-5:
            raise ValueError(f"Master bounds do not match the index: {name}")
    results, broad_phase = [], []
    for module, x in (("HEAD", 0), ("CHEST", 150), ("ABDOMEN", 300)):
        for side in (1, -1):
            motor = placed_motor(raw, x, side)
            bounds = B.bounds(motor)
            excluded, tested = [], []
            for name, part in sorted(parts.items()):
                record = index["parts"][name]
                if record["kind"] == "RESERVE" or record["role"] == "motor":
                    continue
                gap = axis_gap(bounds, part["bounds"])
                if gap > 3.0:
                    excluded.append(gap)
                    continue
                tested.append(name)
                shape = part["shape"]
                if B.n_solids(shape) == 0:
                    raise ValueError(f"Candidate is not a solid: {name}")
                distance = BRepExtrema_DistShapeShape(motor, shape)
                if not distance.IsDone():
                    raise RuntimeError(f"Surface distance failed: {name}")
                row = {"module": module, "side": side, "part": name, "role": record["role"],
                       "aabb_axis_gap_mm": gap, "min_distance_mm": distance.Value(),
                       "closest_supplier_mm": list(distance.PointOnShape1(1).Coord()),
                       "closest_other_mm": list(distance.PointOnShape2(1).Coord())}
                if distance.Value() < 1e-5:
                    row.update(common_surface_details(motor, shape))
                results.append(row)
                print(f"{module} {side:+}: {name}: distance {distance.Value():.6f} mm", flush=True)
            broad_phase.append({"module": module, "side": side, "supplier_bounds_mm": bounds,
                                "tested_parts": tested, "excluded_part_count": len(excluded),
                                "smallest_excluded_axis_gap_mm": min(excluded, default=None)})
    report = {"source_step_sha256": MASTER_SHA, "supplier_step_sha256": SUPPLIER_SHA,
              "index_sha256": sha256(args.index.read_bytes()),
              "script_sha256": sha256(Path(__file__).read_bytes()),
              "supplier_input": str(args.supplier_step), "supplier_solid_count": 0,
              "manufacturing_release": False, "solid_interference_volume_test_performed": False,
              "method": "Exact BRep surface-to-solid distance; Common surface area; trimmed-face 3x3 UV samples classified IN/ON/OUT at 1e-7 mm. IN depth uses distance to target solid boundary shells, not solid interior distance.",
              "frame": "Static R36J assembly. Rotate supplier 180 degrees about y at origin; translate (74.99970347557866,70.87,30.00021885031502); side -1 rotates 180 degrees about z through (75,0,30); translate module x by 0/150/300.",
              "interpretation": "Motor-seat/cap and shaft-wheel interfaces are expected mating-contact candidates; inspect each common face and sample before classifying it. Any micron-scale reference penetration or zero nominal clearance still requires tolerance/preload review and does not by itself establish harmful physical interference. A null sampled depth means no IN sample was found, never proof of zero penetration.",
              "limitations": ["No OEM bracket, accessory bolts, mated plug or cable in supplier input.",
                              "No supplier solid exists; no collision volume is inferred from open surfaces.",
                              "Finite surface samples are not an exhaustive penetration-depth search.",
                              "Dimension tolerances, print variation, flexure, operating loads and articulation are not validated.",
                              "All non-reserve, non-motor master parts are broad-phase screened. Axis separation greater than 3 mm excludes a pair; remaining pairs use exact shape distance."],
              "broad_phase": broad_phase, "pairs": results}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n")
    print(f"Wrote {len(results)} exact-distance pairs to {args.output}")


if __name__ == "__main__":
    main()
