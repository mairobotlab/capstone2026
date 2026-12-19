"""Isolated P1 motor-can clamp candidate for the purchased Waveshare motor.

Replaces the printed cap interface, NOT an adapter for the supplied white
bracket. Leaves the production master/index/BOM/STLs/3MFs untouched. All outputs
remain engineering candidates pending physical fit and retention trials.
"""
from pathlib import Path
import gzip
import hashlib
import json
import math
import sys

import numpy as np
import trimesh
from OCP.BRep import BRep_Builder
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepTools import BRepTools
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SHELL
from OCP.TopoDS import TopoDS_Shape
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.gp import gp_Trsf

import cadlib as B
from step_io import read_parts
from audit_motor_mount import read_checked

HARDWARE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(HARDWARE / "print/source"))
from build_fit_coupons import binary_triangles, verified_layout
sys.path.insert(0, str(HARDWARE / "parts/source"))
from audit_motor_supplier_surfaces import common_surface_details, placed_motor

MASTER_SHA = "a981a0133f095adbbbda7b63b49c813b758cbc05c84323756cb8e1839a5234f7"
SUPPLIER_SHA = "e2de889966883c48c9243ea84fd30a48f6b0aa944788f0d66fbca97c138e2215"
SUPPLIER = HARDWARE / "parts/research/DCGM-N20-12V-EN-200RPM-3D/DCGM-N20-12V-EN-200RPM/GM12-N20-BBR-298-10D.STEP"
DEST = HARDWARE / "cad/prototypes/motor-can-clamp-p1"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def rigid(shape, matrix):
    transform = gp_Trsf()
    transform.SetValues(*[float(value) for row in matrix for value in [*row, 0]])
    return BRepBuilderAPI_Transform(shape, transform, True).Shape()


def placement(shape, module_x, side):
    if side < 0:
        shape = B.rot(shape, (75, 0, 30), (0, 0, 1), 180)
    return B.move(shape, module_x, 0, 0)


def cap_shape():
    # Closed can only: y76..83.5 is behind gearbox rear y85.97.
    # R6 is the archived can's curved nominal surface, not an inferred bracket.
    contact = B.cut(B.box(68, 82, 76, 83.5, 33.5, 39),
                    B.cyly(75, 75.9, 30, 6.0, 7.7))
    cap = B.fuse(B.box(60, 68, 76, 94.5, 30.6, 39),
                 B.box(82, 90, 76, 94.5, 30.6, 39), contact)
    for x in (63, 87):
        cap = B.cut(cap, B.cylz(x, 90.5, 29, 1.65, 12))
    return cap


def rail_features():
    relief = B.box(69.7, 80.3, 85.8, 95.3, 23.7, 37)
    cradle = B.cut(B.box(68.5, 81.5, 76, 83.5, 23.7, 28.5),
                   B.cyly(75, 75.9, 30, 6.0, 7.7))
    # Side flats provide anti-roll travel limits while the curved saddle carries
    # clamp load. Their nominal 0.2 mm/side clearance is a P1 trial choice.
    guides = [B.box(68.5, 69.8, 76, 83.5, 28, 30),
              B.box(80.2, 81.5, 76, 83.5, 28, 30)]
    # Capture stationary front plate edges, avoiding the open gear train.
    # Plate rear/front y94.2/95.0; rear stops y94.0, existing front stop y95.3.
    stops = [B.box(69.4, 70.5, 93.2, 94, 23.65, 29),
             B.box(79.5, 80.6, 93.2, 94, 23.65, 29)]
    return relief, [cradle, *guides, *stops], stops


def candidate_nut(x, y=90.5, z0=14.3):
    radius = 5.5 / math.sqrt(3)
    points = [(x + radius * math.cos(k * math.pi / 3),
               y + radius * math.sin(k * math.pi / 3)) for k in range(6)]
    return B.cut(B.prism_xy(points, z0, z0 + 2.4), B.cylz(x, y, z0 - .1, 1.5, 2.6))


def nut_insertion_envelope(x):
    # Exact convex sweep of the outer hexagon along y70.5 -> 90.5. Keeping
    # the central hole filled is conservative for clearance against the rail.
    r, h, y = 5.5 / math.sqrt(3), 2.75, 90.5
    points = [(x + r, y - 20), (x + r, y), (x + r / 2, y + h),
              (x - r / 2, y + h), (x - r, y), (x - r, y - 20),
              (x - r / 2, y - 20 - h), (x + r / 2, y - 20 - h)]
    return B.prism_xy(points, 14.1, 16.5)


def checked_solid(shape, name):
    if not BRepCheck_Analyzer(shape).IsValid() or B.n_solids(shape) != 1:
        raise ValueError(f"Not one valid solid: {name}")


def export_stl(shape, path):
    """Keep enclosed void boundaries; they are not detached material pieces."""
    BRepMesh_IncrementalMesh(shape, .01, False, .15, True)
    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    if not writer.Write(shape, str(path)):
        raise ValueError("STL write failed")
    triangles = binary_triangles(path)
    vertices, inverse = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    mesh = trimesh.Trimesh(vertices, inverse.reshape(-1, 3), process=False)
    if not mesh.is_watertight or not mesh.is_winding_consistent or not mesh.is_volume:
        raise ValueError("STL is not an oriented closed volume")
    boundaries = list(mesh.split(only_watertight=False))
    outers = [part for part in boundaries if part.volume > 1e-8]
    voids = [part for part in boundaries if part.volume < -1e-8]
    if len(outers) != 1 or len(outers) + len(voids) != len(boundaries):
        raise ValueError("STL has detached positive-volume material or zero-volume shells")
    explorer = TopExp_Explorer(shape, TopAbs_SHELL)
    brep_shells = 0
    while explorer.More():
        brep_shells += 1
        explorer.Next()
    if brep_shells != len(boundaries):
        raise ValueError("STL shell count differs from valid single-solid BREP")
    for void in voids:
        if not void.is_watertight or not void.is_winding_consistent:
            raise ValueError("Invalid internal cavity boundary")
        if not outers[0].contains(np.vstack([void.vertices, void.triangles_center])).all():
            raise ValueError("Negative boundary is not enclosed by the outer material boundary")
    bounds = np.array(B.bounds(shape)).reshape(2, 3)
    if not np.allclose(mesh.bounds, bounds, rtol=0, atol=.011):
        raise ValueError("STL/BREP bounds exceed tessellation deflection")
    volume = B.volume(shape)
    error = abs(mesh.volume - volume) / volume
    if error > .001:
        raise ValueError("STL/BREP volume error exceeds0.1%")
    return {"triangles": len(triangles), "watertight": True, "consistent_winding": True,
            "material_solids": 1, "mesh_boundary_shells": len(boundaries),
            "enclosed_void_boundaries": len(voids), "brep_shells": brep_shells,
            "brep_volume_mm3": volume, "stl_volume_mm3": float(mesh.volume),
            "stl_bounds_mm": mesh.bounds.tolist(), "mesh_relative_volume_error": error,
            "mesh_linear_deflection_mm": .01, "mesh_angular_deflection_rad": .15}


def export_part(name, shape, rotation):
    checked_solid(shape, name)
    brep = DEST / "brep" / (name + ".brep")
    BRepTools.Write_s(shape, str(brep))
    oriented = rigid(shape, rotation)
    bounds = B.bounds(oriented)
    translation = [-value for value in bounds[:3]]
    oriented = B.move(oriented, *translation)
    stl = DEST / "stl" / (name + ".stl")
    mesh = export_stl(oriented, stl)
    return {"name": name, "brep": str(brep.relative_to(DEST)), "brep_sha256": digest(brep),
            "stl": str(stl.relative_to(DEST)), "stl_sha256": digest(stl),
            "master_coordinate_bounds_mm": B.bounds(shape),
            "print_rotation_matrix": np.asarray(rotation).tolist(),
            "print_translation_mm": translation, "manufacturing_release": False, **mesh}


def main():
    source_script_sha = digest(Path(__file__))
    index_path = HARDWARE / "cad/model-index.json"
    index = json.loads(index_path.read_text())
    if (hashlib.sha256(gzip.decompress((HARDWARE / "cad/MASCOT.step.gz").read_bytes())).hexdigest() != MASTER_SHA
            or index["source_step_sha256"] != MASTER_SHA):
        raise ValueError("Production master changed; review before rebuilding P1")
    if digest(SUPPLIER) != SUPPLIER_SHA:
        raise ValueError("Supplier reference changed")
    layouts = json.loads((HARDWARE / "print/layout/layout-checks.json").read_text())
    prints = json.loads((HARDWARE / "cad/print-manifest.json").read_text())
    if any(record["source_step_sha256"] != MASTER_SHA for record in (layouts, prints)):
        raise ValueError("Production print provenance changed")
    for subdirectory in ("brep", "stl", "references"):
        (DEST / subdirectory).mkdir(parents=True, exist_ok=True)
    raw = read_parts(SUPPLIER)[0]["shape"]
    if B.n_solids(raw) != 0:
        raise ValueError("Expected the archived open-surface motor reference")
    local_cap = cap_shape()
    relief, additions, rear_stops = rail_features()
    # This region fully contains all rail changes. Fastener axes x63/87 and
    # their z14.1..16.7 nut slots are outside it and must remain unmodified.
    change_region = B.box(68, 82, 75.9, 95.31, 23.5, 37.01)
    cap_rotation = np.diag([1, -1, -1])  # broad flat bolt-head face on the bed
    lower_rotation = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]])
    replacements, nut_replacements, rails, caps, proofs = [], [], {}, {}, []
    source_cache_hashes = {}
    for module, origin in (("HEAD", 0), ("CHEST", 150), ("ABDOMEN", 300)):
        for side, suffix in ((1, "L"), (-1, "R")):
            old_name = f"{module}_lower_{suffix}"
            source = read_checked(old_name, index)
            source_cache_hashes[old_name] = digest(HARDWARE / "cad/cache" / (old_name + ".brep"))
            changed = B.cut(source, placement(relief, origin, side))
            for addition in additions:
                changed = B.fuse(changed, placement(addition, origin, side))
            checked_solid(changed, old_name)
            region = placement(change_region, origin, side)
            original_outside = B.cut(source, region)
            changed_outside = B.cut(changed, region)
            removed_outside = B.volume(B.cut(original_outside, changed_outside))
            added_outside = B.volume(B.cut(changed_outside, original_outside))
            if abs(removed_outside) > 1e-5 or abs(added_outside) > 1e-5:
                raise ValueError("Rail geometry outside the declared change region was altered")
            if not np.allclose(B.bounds(source), B.bounds(changed), rtol=0, atol=1e-6):
                raise ValueError("Rail's overall envelope changed")
            rotation, layout_reference = verified_layout(old_name, layouts, prints)
            record = export_part(old_name, changed, rotation)
            record.update(replaces=old_name, role="lower_base", source_layout=layout_reference)
            replacements.append(record)
            rails[old_name] = changed
            cap_name = f"{module}_motor_cap_{side}"
            cap = placement(local_cap, origin, side)
            # Placement's ±y reversal is reversed for STL export, so all caps
            # have the same usable physical form and top-down print direction.
            placed_rotation = cap_rotation if side > 0 else cap_rotation @ np.diag([-1, -1, 1])
            record = export_part(cap_name, cap, placed_rotation)
            record.update(replaces=cap_name, role="motor_cap")
            replacements.append(record)
            caps[cap_name] = cap
            printed_overlap = B.common_volume(changed, cap)
            if printed_overlap is None or printed_overlap > 1e-5:
                raise ValueError("New rail and cap intersect")
            fasteners = []
            for x in (63, 87):
                shank = placement(B.cylz(x, 90.5, 8, 1.5, 35), origin, side)
                overlaps = {"rail": B.common_volume(changed, shank), "cap": B.common_volume(cap, shank)}
                if any(value is None or value > 1e-5 for value in overlaps.values()):
                    raise ValueError("M3 shank passage blocked")
                # Original names follow global local-x location after rotation.
                named_x = x if side > 0 else 150 - x
                nut_name = f"{module}_motor_cap_nut_M3_{side}_{named_x}"
                nut = placement(candidate_nut(x), origin, side)
                checked_solid(nut, nut_name)
                path = DEST / "references" / (nut_name + ".brep")
                BRepTools.Write_s(nut, str(path))
                nut_replacements.append({"replaces": nut_name, "brep": str(path.relative_to(DEST)),
                                         "sha256": digest(path), "candidate_only": True,
                                         "AF_mm": 5.5, "thickness_mm": 2.4,
                                         "loaded_z_range_mm": [14.3, 16.7], "actual_inventory_confirmed": False})
                free = placement(candidate_nut(x, z0=14.1), origin, side)
                sweep = placement(nut_insertion_envelope(x), origin, side)
                nut_checks = {"free_position_overlap_mm3": B.common_volume(changed, free),
                              "loaded_position_overlap_mm3": B.common_volume(changed, nut),
                              "rear_insertion_sweep_overlap_mm3": B.common_volume(changed, sweep)}
                if any(value is None or value > 1e-5 for value in nut_checks.values()):
                    raise ValueError(f"Candidate nut or insertion sweep blocked: {nut_name}: {nut_checks}")
                fasteners.append({"x_local_before_side_rotation_mm": x, "y_local_mm": 90.5,
                                  "M3_shank_overlap_mm3": overlaps, **nut_checks})
            proofs.append({"rail": old_name, "cap": cap_name,
                           "change_region_master_bounds_mm": B.bounds(region),
                           "removed_volume_outside_region_mm3": removed_outside,
                           "added_volume_outside_region_mm3": added_outside,
                           "overall_bounds_unchanged": True, "rail_cap_overlap_mm3": printed_overlap,
                           "fasteners": fasteners})
            print(module, suffix, "rail/cap exported; unchanged outside local region; M3/nut path checked", flush=True)

    head_rail = rails["HEAD_lower_L"]
    local_mount = B.common(head_rail, B.box(58, 92, 74, 96.5, 8, 31))
    coupon = export_part("P1_MOTOR_FIT_LOCAL_MOUNT", local_mount, lower_rotation)
    coupon.update(purpose="One-motor bench fit excerpt; same rail layer direction, cropped support footprint; not a strength specimen")
    fit_step = DEST / "P1_MOTOR_FIT_ASSEMBLY.step"
    motor = placed_motor(raw, 0, 1)
    B.export_step(fit_step, {"P1_LOCAL_MOUNT": local_mount, "P1_CAN_CAP": local_cap,
                           "WAVESHARE_MOTOR_OPEN_SURFACE_REFERENCE": motor}, "P1_MOTOR_FIT_ONLY")
    fit_readback = read_parts(fit_step)
    if len(fit_readback) != 3 or sum(B.n_solids(part["shape"]) for part in fit_readback) != 2:
        raise ValueError("Fit STEP readback differs from two printed solids plus surface reference")
    # Keep explicit supplier surfaces separate from all printed replacement BREPs.
    overlays = []
    for module, origin in (("HEAD", 0), ("CHEST", 150), ("ABDOMEN", 300)):
        for side in (1, -1):
            name = f"{module}_WAVESHARE_MOTOR_SURFACE_REF_{side}"
            path = DEST / "references" / (name + ".brep")
            surface = placed_motor(raw, origin, side)
            if not BRepCheck_Analyzer(surface).IsValid() or B.n_solids(surface) != 0:
                raise ValueError("Invalid supplier open-surface overlay")
            BRepTools.Write_s(surface, str(path))
            overlays.append({"name": name, "brep": str(path.relative_to(DEST)), "sha256": digest(path),
                             "solids": 0, "brep_valid": True, "supplier_surface_only": True,
                             "module": module})
    surface_checks = {}
    for label, shape in (("cap", local_cap), ("rail", head_rail)):
        result = common_surface_details(motor, shape)
        # Every nominal source contact must stay inside the closed-can band.
        for face in result["common_faces"]:
            bounds = face["bounds_mm"]
            if bounds[1] < 76 - 1e-6 or bounds[4] > 83.5 + 1e-6:
                raise ValueError("Supplier motor contact outside closed-can clamp band")
        if result["max_sampled_depth_mm"] is not None and result["max_sampled_depth_mm"] > .001:
            raise ValueError("Unexpected source-surface penetration beyond nominal alignment discrepancy")
        surface_checks[label] = result
    for i, stop in enumerate(rear_stops):
        distance = BRepExtrema_DistShapeShape(motor, stop)
        if not distance.IsDone() or distance.Value() < 1e-5:
            raise ValueError("Rear axial stop contacts supplier motor in nominal pose")
        surface_checks[f"rear_stop_{i}_nominal_distance_mm"] = distance.Value()
    report = {"candidate": "MOTOR_CAN_CLAMP_P1", "source_step_sha256": MASTER_SHA,
              "supplier_step_sha256": SUPPLIER_SHA, "generator_sha256": source_script_sha,
              "source_cache_sha256": source_cache_hashes, "units": "mm", "manufacturing_release": False,
              "description": "Custom printed closed-can clamp; supplied white bracket is omitted, not made compatible.",
              "nominal_datums": {"shaft_x_local_mm": 75, "shaft_z_mm": 30, "gearbox_front_abs_y_mm": 95,
                                  "wheel_placement_changed": False, "M3_hole_pitch_mm": 24,
                                  "bolt_head_bearing_z_mm": 39, "M3x30_tip_z_mm": 9,
                                  "closed_can_clamp_abs_y_mm": [76, 83.5], "can_saddle_radius_mm": 6,
                                  "cap_ear_gap_at_nominal_pose_mm": .6,
                                  "side_flat_guide_clearance_per_side_nominal_mm": .2,
                                  "front_plate_source_abs_y_mm": [94.2, 95.0],
                                  "axial_stop_faces_abs_y_mm": [94.0, 95.3],
                                  "nominal_axial_backup_travel_mm": {"inward": .2, "outward": .3}},
              "assumptions": ["R6 curved can profile comes from supplier STEP; its actual dimensional tolerance is unpublished.",
                              "Manufacturer 10±0.1 and12±0.1 dimensions describe gearbox front, not a guaranteed can tolerance.",
                              "0.6 mm ear gap and 0.2 mm side guide clearance are prototype design choices, not measured printer compensation.",
                              "Axial stops are backup travel limits on the stationary front plate edges. Clamp friction must prevent routine sliding/rolling.",
                              "PETG creep, can deformation, allowable clamp force, bolt torque and operational axial/rotational retention require physical tests.",
                              "Existing nut-slot geometry is retained. Standard AF5.5×2.4 M3 nut is a candidate only; actual 12-nut inventory is not confirmed."],
              "printed_replacements": replacements, "fit_coupon": coupon,
              "fit_assembly_step": {"file": fit_step.name, "sha256": digest(fit_step), "readback_printed_solids": 2,
                                    "readback_supplier_solids": 0},
              "hardware_policy": {"preserve": [name for name, row in index["parts"].items()
                                                 if row["role"] == "motor_cap_fastener" and "bolt" in name],
                                  "replace_candidate_nuts": nut_replacements,
                                  "remove_inaccurate_motor_refs": [name for name, row in index["parts"].items() if row["role"] == "motor"],
                                  "supplier_surface_overlays": overlays,
                                  "stock_requirement": "12 existing M3x30 bolts plus12 matching M3 nuts; do not double-book FIT0064's18 column nuts"},
              "six_mount_checks": proofs, "supplier_surface_contact_checks_HEAD_plus": surface_checks,
              "limitations": ["No full robot motion/thermal/load qualification; no print-specific tolerance qualification.",
                              "Supplier STEP is open surfaces; no motor collision volume was inferred.",
                              "Surface samples verify reference contacts, not actual manufactured compliance.",
                              "Combined-candidate component interference must be checked after merging other modifications.",
                              "Plugged cable envelope remains outside the supplier model."]}
    if digest(Path(__file__)) != source_script_sha:
        raise ValueError("Generator changed during execution")
    (DEST / "prototype-manifest.json").write_text(json.dumps(report, indent=2) + "\n")
    integration = {"source_step_sha256": MASTER_SHA, "manufacturing_release": False,
                   "replacements": {record["replaces"]: record["brep"]
                                    for record in [*replacements, *nut_replacements]},
                   "removed_parts": report["hardware_policy"]["remove_inaccurate_motor_refs"],
                   "added_parts": {record["name"]: {"file": record["brep"], "kind": "SURFACE_REFERENCE",
                                    "role": "motor", "module": record["module"],
                                    "note": "Official Waveshare open-surface reference; zero solids; not eligible for solid-volume collision certification"}
                                   for record in overlays},
                   "print_files": {record["replaces"]: record["stl"] for record in replacements},
                   "candidate_nut_inventory_confirmed": False,
                   "fit_coupon_stl": coupon["stl"], "fit_assembly_step": fit_step.name}
    metadata = {}
    for record in replacements:
        note = ("P1 closed-can R6 clamp, local |Y|76..83.5; gearbox top left open. "
                "24 mm M3 pitch, nominal0.6 mm ear gap, bolt-head bearing Z39. "
                "Supplied white bracket omitted. Physical preload/retention trial pending."
                if record["role"] == "motor_cap" else
                "P1 R6 closed-can saddle, gearbox-pocket relief and stationary front-plate side stops. "
                "Original R36J geometry outside the declared motor-region change box is preserved. "
                "Original fastener slots and overall rail envelope retained. Physical trial pending.")
        metadata[record["replaces"]] = {"note": note, "manufacturing_release": False}
    for record in nut_replacements:
        metadata[record["replaces"]] = {
            "note": "Candidate M3 hex nut AF5.5/thickness2.4, loaded Z14.3..16.7. "
                    "Nominal free/loaded fit and rear insertion sweep pass the unchanged slot. "
                    "Actual12-nut inventory and physical fit unconfirmed.",
            "manufacturing_release": False}
    integration["replacement_metadata"] = metadata
    (DEST / "replacements.json").write_text(json.dumps(integration, indent=2) + "\n")
    print("P1 ready: 12 replacement BREPs/STLs, 12 candidate nuts, 6 surface overlays, local fit STEP/coupon", flush=True)


if __name__ == "__main__":
    main()
