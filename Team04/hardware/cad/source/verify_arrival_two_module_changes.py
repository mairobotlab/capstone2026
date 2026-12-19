"""Independent HEAD+ABDOMEN cross-module audit of arrival-candidate changes.

ABDOMEN shifts -150 mm. Reuses only the hash-bound baseline *closed-pose*
cross-module result; tests added material against current opposite-module
geometry and unchanged moving parts against opposite-module additions.
It does not claim a complete new two-module motion qualification.
"""
from pathlib import Path
import gzip
import hashlib
import json

import cadlib as B
from audit_motor_mount import read_checked
from verify_arrival_c1_engagement import expected_shapes as c1_design_screws
from prototype_pi45_layout import build_variant
from OCP.BRep import BRep_Builder
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepTools import BRepTools
from OCP.TopoDS import TopoDS_Shape

CAD = Path(__file__).resolve().parents[1]
CANDIDATE = CAD / "prototypes/arrival-fit-candidate"
OUT = CAD / "prototypes/arrival-two-module-check"
BASE_SHA = "a981a0133f095adbbbda7b63b49c813b758cbc05c84323756cb8e1839a5234f7"
EPS = .001


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def overlaps(a, b):
    return all(min(a[k + 3], b[k + 3]) - max(a[k], b[k]) > 1e-5 for k in range(3))


def surface_boxes_near(a, b):
    # Include touching/zero-thickness surface boxes; a strict positive-volume
    # broad phase would silently discard possible boundary contact.
    return all(max(a[k], b[k]) - min(a[k + 3], b[k + 3]) <= 1e-5 for k in range(3))


def volume_overlap(a, b):
    result = B.common_volume(a, b)
    if result is None:
        raise RuntimeError("Boolean failure is not a clearance result")
    return max(0., result)


def main():
    generator_sha = sha(Path(__file__))
    index_path = CANDIDATE / "model-index.json"
    index = json.loads(index_path.read_text())
    combined_path = CANDIDATE / "combined-verification.json"
    combined = json.loads(combined_path.read_text())
    provenance_path = CANDIDATE / "baseline-cache-provenance.json"
    provenance = json.loads(provenance_path.read_text())
    baseline_path = CAD / "verification/two-module-interference.json"
    baseline = json.loads(baseline_path.read_text())
    original_index = json.loads((CAD / "model-index.json").read_text())
    if not (index["parent_step_sha256"] == baseline["source_step_sha256"]
            == original_index["source_step_sha256"] == BASE_SHA and baseline["pass_"]
            and baseline["failures"] == 0):
        raise ValueError("Candidate/baseline two-module provenance does not agree")
    if not (combined["pass_nominal_checks"] and combined["candidate_step_sha256"] == index["source_step_sha256"]
            and combined["generator_sha256"] == sha(CAD / "source/build_arrival_candidate.py")):
        raise ValueError("Combined proof/generator/STEP mismatch; unchanged-moving proof not established")
    # The hash-bound combined generator explicitly asserts IsSame with its
    # baseline input shapes for every moving part before sampling its motions.
    input_paths = [index_path, combined_path, provenance_path, baseline_path, CAD / "model-index.json",
                   CAD / "MASCOT.step", CAD / "source/build_arrival_candidate.py",
                   CAD / "source/verify_arrival_c1_engagement.py",
                   CAD / "source/prototype_c1_screw_mount.py",
                   CAD / "source/prototype_pi45_layout.py",
                   CANDIDATE / "MASCOT_ARRIVAL_CANDIDATE.step.gz"]
    input_hashes = {str(path.relative_to(CAD)): sha(path) for path in input_paths}
    if sha(CAD / "MASCOT.step") != BASE_SHA:
        raise ValueError("Baseline master differs from inherited proof")
    payload = gzip.decompress((CANDIDATE / "MASCOT_ARRIVAL_CANDIDATE.step.gz").read_bytes())
    if hashlib.sha256(payload).hexdigest() != index["source_step_sha256"]:
        raise ValueError("Candidate STEP/index mismatch")
    del payload
    # Reuse the composer's completed full STEP roundtrip and its exact source
    # files. A second full import exceeded the execution limit (exit143).
    # Baseline caches have a separate fresh-master byte-identity proof.
    if not (combined["step_roundtrip"]["all_valid"] and combined["step_roundtrip"]["all_bounds_match"]
            and combined["step_roundtrip"]["solid_volumes_match"]):
        raise ValueError("Candidate STEP roundtrip failed")
    proven_cache = provenance["cache_sha256_before"]
    if proven_cache != provenance["cache_sha256_after"] or proven_cache != combined["baseline_cache_sha256"]:
        raise ValueError("Master-cache proof and composer inputs differ")
    source_manifest = json.loads((CANDIDATE / "manifest.json").read_text())
    artifact_hashes = {row["file"]: row["sha256"] for row in source_manifest["files"]}
    source_breps = {}
    for folder in ("motor-can-clamp-p1", "mf-column-joint"):
        patch_path = CAD / "prototypes" / folder / "replacements.json"
        if sha(patch_path) != combined["source_files"][str(patch_path.relative_to(CAD))]:
            raise ValueError("Candidate patch differs from compositor input")
        input_hashes[str(patch_path.relative_to(CAD))] = sha(patch_path)
        patch = json.loads(patch_path.read_text())
        source_breps.update({name: patch_path.parent / relative for name, relative in patch["replacements"].items()})
        source_breps.update({name: patch_path.parent / record["file"] for name, record in patch.get("added_parts", {}).items()})
    cache_hashes = {}
    original_shapes = {}
    def original(name):
        if name not in original_shapes:
            path = CAD / "cache" / (name + ".brep")
            cache_hashes[name] = sha(path)
            if cache_hashes[name] != proven_cache[name]:
                raise ValueError("Baseline cache differs from fresh-master proof")
            original_shapes[name] = read_checked(name, original_index)
        return original_shapes[name]
    generated, _ = c1_design_screws()
    pi_design_path = CAD / "prototypes/pi45-common-layout/design-inputs.json"
    pi_design = json.loads(pi_design_path.read_text())
    if pi_design["generator_sha256"] != sha(CAD / "source/prototype_pi45_layout.py"):
        raise ValueError("Pi generator differs from audited source")
    input_hashes[str(pi_design_path.relative_to(CAD))] = sha(pi_design_path)
    for module, dx in (("HEAD", 0), ("ABDOMEN", 300)):
        refs, _ = build_variant("Pi5", module, dx, original)
        generated.update(refs)
    print("Loaded candidate provenance; reconstructing exact compositor inputs", flush=True)
    meta = {name: record for name, record in index["parts"].items()
            if record["module"] in ("HEAD", "ABDOMEN")}
    shapes, bounds = {}, {}
    for name, record in meta.items():
        if record.get("inherited_R36J", False):
            shape = original(name)
        elif record["kind"] == "PRINT":
            path = CANDIDATE / "changed-brep" / (name + ".brep")
            if sha(path) != artifact_hashes[str(path.relative_to(CANDIDATE))]:
                raise ValueError("Exported candidate BREP differs from manifest")
            input_hashes[str(path.relative_to(CAD))] = sha(path)
            shape = TopoDS_Shape()
            if not BRepTools.Read_s(shape, str(path), BRep_Builder()):
                raise ValueError("Cannot load candidate BREP")
        elif name in source_breps:
            path = source_breps[name]
            relative = str(path.relative_to(CAD))
            if sha(path) != combined["source_files"][relative]:
                raise ValueError("Replacement reference differs from compositor input")
            input_hashes[relative] = sha(path)
            shape = TopoDS_Shape()
            if not BRepTools.Read_s(shape, str(path), BRep_Builder()):
                raise ValueError("Cannot load candidate reference")
        elif name in generated:
            shape = generated[name]
        else:
            raise ValueError("Unresolved candidate input: " + name)
        if not BRepCheck_Analyzer(shape).IsValid():
            raise ValueError(f"Invalid candidate shape: {name}")
        if max(abs(a-b) for a,b in zip(B.bounds(shape),record["bounds_mm"])) > .001:
            raise ValueError("Reconstructed candidate bounds differ: " + name)
        if B.n_solids(shape) and abs(B.volume(shape)-record["volume_mm3"]) > max(.01,abs(record["volume_mm3"])*1e-6):
            raise ValueError("Reconstructed candidate volume differs: " + name)
        if record["module"] == "ABDOMEN":
            shape = B.move(shape, dx=-150)
        shapes[name], bounds[name] = shape, B.bounds(shape)
    physical = [name for name in meta if meta[name]["kind"] != "RESERVE" and B.n_solids(shapes[name])]
    surfaces = [name for name in meta if not B.n_solids(shapes[name])]
    changed = [name for name in physical if not meta[name].get("inherited_R36J", False)]
    print("Candidate inputs checked; computing added-material deltas", flush=True)
    added, delta_volumes = {}, {}
    for name in changed:
        shape = shapes[name]
        if name in original_index["parts"]:
            old_shape = original(name)
            if meta[name]["module"] == "ABDOMEN":
                old_shape = B.move(old_shape, dx=-150)
            shape = B.cut(shape, old_shape)
        volume = B.volume(shape)
        delta_volumes[name] = volume
        if volume > EPS:
            added[name] = (shape, B.bounds(shape))
    new_budgets = {name: (shapes[name], bounds[name]) for name in meta
                   if meta[name]["kind"] == "RESERVE" and not meta[name].get("inherited_R36J", False)}
    report = {"candidate_step_sha256": index["source_step_sha256"],
              "candidate_index_sha256": sha(index_path), "baseline_step_sha256": BASE_SHA,
              "baseline_closed_pose_check_sha256": sha(baseline_path),
              "generator_sha256": generator_sha, "configuration": "HEAD unchanged; ABDOMEN translated -150 mm along X; CHEST absent",
              "input_sha256": input_hashes, "baseline_cache_sha256": cache_hashes,
              "geometry_loading": "Exact hash-bound compositor input BREPs plus deterministic C1/Pi design references; inherited shapes byte-bound to a fresh-master cache proof. Composer full STEP roundtrip is reused; no second independent candidate STEP import.",
              "unchanged_moving_proof": "Hash-bound combined generator explicitly asserts candidate moving shapes IsSame(loaded baseline input shapes). See combined report for baseline-cache provenance.",
              "motion_sampling_step_deg": 1,
              "motion_angle_ranges_deg": {"HEAD_hook": [0, -75], "HEAD_gate": [0, 90], "ABDOMEN_gate": [0, -90]},
              "manufacturing_release": False, "physical_fit_pass": False,
              "changed_physical_parts": changed, "added_material_volumes_mm3": delta_volumes,
              "static_added_material_hits": [], "new_budget_cross_module_hits": [],
              "surface_reference_unresolved_contacts": [], "motion_added_material_hits": [],
              "motion_new_budget_hits": [], "motion_surface_y_separation": [], "counts": {},
              "scope": "Cross-module changes only. Closed-pose unchanged pairs inherit passing R36J H-A check. Current Pi5 representation and its new external-space budgets are included. Existing full H-A motion, Pi4 alternative, dynamics, forces, actual cables and hardware tolerances are not qualified."}
    counts = report["counts"]
    counts.update(static_delta_cross_pairs=0, static_boolean_pairs=0, new_budget_cross_pairs=0,
                  surface_cross_pairs=0, surface_exact_distance_pairs=0, motion_poses=0,
                  motion_broad_pairs=0, motion_boolean_pairs=0)
    for name, (shape, box) in added.items():
        for other in physical:
            if meta[name]["module"] == meta[other]["module"]:
                continue
            counts["static_delta_cross_pairs"] += 1
            if overlaps(box, bounds[other]):
                counts["static_boolean_pairs"] += 1
                value = volume_overlap(shape, shapes[other])
                if value > EPS:
                    report["static_added_material_hits"].append({"added_material_of": name, "other": other, "volume_mm3": value})
    print("Static cross-module deltas complete", flush=True)
    # New reference surfaces can extend beyond the removed generic motors.
    # Screen them against all current opposite-module physical parts, not only
    # against other changed material. Never use an open-surface volume test.
    for name in surfaces:
        if meta[name].get("inherited_R36J", False):
            continue
        for other in physical:
            if meta[name]["module"] == meta[other]["module"]:
                continue
            counts["surface_cross_pairs"] += 1
            if surface_boxes_near(bounds[name], bounds[other]):
                counts["surface_exact_distance_pairs"] += 1
                distance = BRepExtrema_DistShapeShape(shapes[name], shapes[other])
                if not distance.IsDone() or distance.Value() <= 1e-5:
                    report["surface_reference_unresolved_contacts"].append({"surface": name, "other": other})
    for name, (shape, box) in new_budgets.items():
        for other in physical:
            if meta[name]["module"] == meta[other]["module"]:
                continue
            counts["new_budget_cross_pairs"] += 1
            if overlaps(box, bounds[other]):
                value = volume_overlap(shape, shapes[other])
                if value > EPS:
                    report["new_budget_cross_module_hits"].append({"design_budget": name, "other": other, "volume_mm3": value})
    # This is a new incremental H-A motion check, not an inherited three-module
    # proof. Only unchanged moving parts are eligible for this delta method.
    for mode, module, x in (("hook", "HEAD", 0), ("gate", "HEAD", 0), ("gate", "ABDOMEN", 150)):
        print("Sampling", mode, module, flush=True)
        roles = {"hook", "servo_wheel", "horn_fastener"} if mode == "hook" else {"gate", "gate_wheel", "gate_horn_fastener"}
        moving = [name for name in physical if meta[name]["module"] == module and meta[name]["role"] in roles]
        if not moving or not all(meta[name].get("inherited_R36J", False) and name in original_index["parts"] for name in moving):
            raise ValueError("A moving part changed; incremental method is insufficient")
        # All these axes are parallel to world Y, so strict Y separation is a
        # continuous-angle proof for the supplier surfaces despite no solids.
        for name in moving:
            for other in surfaces:
                if meta[other]["module"] == module:
                    continue
                a, b = bounds[name], bounds[other]
                gap = max(a[1] - b[4], b[1] - a[4], 0.)
                if gap <= 0:
                    raise ValueError("Surface cannot be cleared by Y separation; needs separate reference-surface motion audit")
                report["motion_surface_y_separation"].append({"mode": mode, "moving": name,
                                                              "surface": other, "y_gap_mm": gap})
        pivot = (x + 132, 0, 88) if mode == "hook" else (x + (36.5 if module == "HEAD" else 135), 0, 60)
        obstacles = [(name, shape, box, False) for name, (shape, box) in added.items()
                     if meta[name]["module"] != module]
        obstacles += [(name, shape, box, True) for name, (shape, box) in new_budgets.items()
                      if meta[name]["module"] != module]
        for angle in range(76 if mode == "hook" else 91):
            degrees = -angle if mode == "hook" or module == "ABDOMEN" else angle
            for name in moving:
                counts["motion_poses"] += 1
                shape = B.rot(shapes[name], pivot, (0, 1, 0), degrees)
                box = B.bounds(shape)
                for other, obstacle, obstacle_box, budget in obstacles:
                    counts["motion_broad_pairs"] += 1
                    if overlaps(box, obstacle_box):
                        counts["motion_boolean_pairs"] += 1
                        value = volume_overlap(shape, obstacle)
                        if value > EPS:
                            key = "motion_new_budget_hits" if budget else "motion_added_material_hits"
                            report[key].append({"mode": mode, "module": module, "angle_deg": degrees,
                                                "moving": name, "other": other, "volume_mm3": value})
    keys = ["static_added_material_hits", "new_budget_cross_module_hits", "surface_reference_unresolved_contacts",
            "motion_added_material_hits", "motion_new_budget_hits"]
    report["pass_incremental_nominal_checks"] = not any(report[key] for key in keys)
    report["unchanged_two_module_motion_qualified"] = False
    if sha(Path(__file__)) != generator_sha:
        raise ValueError("Verifier changed during execution")
    for relative, expected in input_hashes.items():
        if sha(CAD / relative) != expected:
            raise ValueError(f"Input changed during execution: {relative}")
    for name, expected in cache_hashes.items():
        if sha(CAD / "cache" / (name + ".brep")) != expected:
            raise ValueError(f"Baseline cache changed during execution: {name}")
    OUT.mkdir(exist_ok=True)
    (OUT / "verification.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({"report": str(OUT / "verification.json"), "pass": report["pass_incremental_nominal_checks"], "counts": counts}))
    if not report["pass_incremental_nominal_checks"]:
        raise RuntimeError("Incremental H-A nominal check found intersections or unresolved surfaces")


if __name__ == "__main__":
    main()
