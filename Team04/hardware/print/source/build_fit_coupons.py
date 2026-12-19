"""Export three unchanged R36J standoff-joint excerpts for physical fit tests.

No hole resizing, tolerance compensation, added feet, production-part edits or
strength qualification. Units: mm. Run using the mascot Python environment.
"""
from pathlib import Path
import gzip
import hashlib
import json
import struct
import sys
import xml.etree.ElementTree as ET
import zipfile

import numpy as np
import trimesh

HARDWARE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(HARDWARE / "cad/source"))
import cadlib as B
from OCP.BRep import BRep_Builder
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.GProp import GProp_GProps
from OCP.StlAPI import StlAPI_Writer
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS, TopoDS_Shape
from OCP.gp import gp_Trsf

MASTER_SHA = "a981a0133f095adbbbda7b63b49c813b758cbc05c84323756cb8e1839a5234f7"
CACHE_SHA = {
    "HEAD_upper_base": "142b4b25646c9fe0d56b9c64e738feca9a008f55ed996e8aed7f1e16a2e206a3",
    "HEAD_lower_L": "df78719047645460023b782700e5efce7dde48c8ffa586c07df1c80f0cdce1fb",
}
SPECS = [
    {"name": "R36J_REF_upper_shallow_92_53", "source": "HEAD_upper_base", "axis_xy": [92, 53],
     "crop_xyz": [84, 45, 63, 100, 61, 100], "bed_axis": 2, "bed_value": 64,
     "through_bore_z": [64, 66.5], "counterbore_z": [66.5, 68]},
    {"name": "R36J_REF_upper_deep_5_m74", "source": "HEAD_upper_base", "axis_xy": [5, -74],
     "crop_xyz": [-3, -82, 63, 13, -66, 100], "bed_axis": 2, "bed_value": 64,
     "through_bore_z": [64, 66.5], "counterbore_z": [66.5, 74]},
    {"name": "R36J_REF_lower_92_53", "source": "HEAD_lower_L", "axis_xy": [92, 53],
     "crop_xyz": [84, 39, 0, 100, 61, 22], "bed_axis": 1, "bed_value": 40,
     "through_bore_z": [10.1, 14], "counterbore_z": None},
]
NS = "{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def binary_triangles(path):
    raw = path.read_bytes()
    count = struct.unpack_from("<I", raw, 80)[0]
    if len(raw) != 84 + 50 * count:
        raise ValueError(f"Not a binary STL: {path}")
    return np.array([struct.unpack_from("<12fH", raw, 84 + 50 * i)[3:12]
                     for i in range(count)]).reshape(-1, 3, 3)


def read_source(name, index):
    path = HARDWARE / "cad/cache" / (name + ".brep")
    if digest(path) != CACHE_SHA[name]:
        raise ValueError(f"Previously audited cache changed: {name}")
    shape = TopoDS_Shape()
    if not BRepTools.Read_s(shape, str(path), BRep_Builder()):
        raise ValueError(f"Cannot read {path}")
    record = index["parts"][name]
    if not BRepCheck_Analyzer(shape).IsValid() or B.n_solids(shape) != 1:
        raise ValueError(f"Invalid or multiple source solids: {name}")
    if not np.allclose(B.bounds(shape), record["bounds_mm"], rtol=0, atol=1e-6):
        raise ValueError(f"Cache/index bounds differ: {name}")
    if abs(B.volume(shape) - record["volume_mm3"]) > 1e-3:
        raise ValueError(f"Cache/index volume differs: {name}")
    return shape


def verified_layout(name, layouts, prints):
    """Check the actual 3MF object against its source STL and recorded rotation."""
    matches = [(plate, row) for plate in layouts["modules"] for row in plate["rows"]
               if row["name"] == name]
    if len(matches) != 1:
        raise ValueError(f"Expected one 3MF instance: {name}")
    plate, row = matches[0]
    path = HARDWARE / "print" / plate["file"]
    if digest(path) != plate["sha256"]:
        raise ValueError("Production 3MF changed")
    stl_record = next(record for record in prints["files"] if record["name"] == name)
    stl_path = HARDWARE / "cad" / stl_record["file"]
    if digest(stl_path) != row["source_stl_sha256"] or row["source_stl_sha256"] != stl_record["sha256"]:
        raise ValueError("Production STL/3MF provenance differs")
    rotation = np.array(row["rotation_matrix"], dtype=float)
    if not np.allclose(rotation @ rotation.T, np.eye(3)) or not np.isclose(np.linalg.det(rotation), 1):
        raise ValueError("3MF rotation is not a rigid proper rotation")
    with zipfile.ZipFile(path) as archive:
        root = ET.fromstring(archive.read("3D/3dmodel.model"))
    if root.attrib["unit"] != "millimeter":
        raise ValueError("3MF units changed")
    obj = next(obj for obj in root.iter(NS + "object") if obj.attrib.get("name") == name)
    mesh = obj.find(NS + "mesh")
    vertices = np.array([[float(vertex.attrib[k]) for k in "xyz"] for vertex in mesh.find(NS + "vertices")])
    faces = np.array([[int(face.attrib[k]) for k in ("v1", "v2", "v3")]
                      for face in mesh.find(NS + "triangles")])
    expected = binary_triangles(stl_path) @ rotation.T + np.array(row["translation_mm"])
    if not np.allclose(vertices[faces], expected, rtol=0, atol=1e-7):
        raise ValueError("Actual 3MF mesh does not match recorded orientation")
    items = [item for item in root.iter(NS + "item") if item.attrib["objectid"] == obj.attrib["id"]]
    if len(items) != 1 or "transform" in items[0].attrib:
        raise ValueError("Unexpected 3MF build transform")
    return rotation, {"file": plate["file"], "sha256": plate["sha256"],
                      "orientation": row["orientation"], "rotation_matrix": rotation.tolist(),
                      "source_stl_sha256": row["source_stl_sha256"], "actual_3mf_mesh_checked": True}


def bore_profiles(shape, xy):
    profiles = []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face(explorer.Current())
        adaptor = BRepAdaptor_Surface(face)
        if adaptor.GetType() == GeomAbs_Cylinder:
            cylinder = adaptor.Cylinder()
            if (np.allclose(cylinder.Location().Coord()[:2], xy, rtol=0, atol=1e-7)
                    and abs(abs(cylinder.Axis().Direction().Z()) - 1) < 1e-7):
                bounds = B.bounds(face)
                profiles.append([2 * cylinder.Radius(), bounds[2], bounds[5],
                                 adaptor.LastUParameter() - adaptor.FirstUParameter()])
        explorer.Next()
    return sorted(profiles)


def original_bed_area(shape, axis, coordinate):
    area = 0.0
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face(explorer.Current())
        adaptor = BRepAdaptor_Surface(face)
        bounds = B.bounds(face)
        if adaptor.GetType() == GeomAbs_Plane and abs(bounds[axis] - coordinate) < 1e-7 and abs(bounds[axis + 3] - coordinate) < 1e-7:
            properties = GProp_GProps()
            BRepGProp.SurfaceProperties_s(face, properties)
            area += properties.Mass()
        explorer.Next()
    return area


def export_stl(shape, destination):
    BRepMesh_IncrementalMesh(shape, 0.01, False, 0.15, True)
    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    if not writer.Write(shape, str(destination)):
        raise RuntimeError("STL export failed")
    triangles = binary_triangles(destination)
    # Merge only coincident float32 vertices for topology inspection; do not repair
    # holes or rewrite the mesh to force validation to pass.
    vertices, inverse = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    mesh = trimesh.Trimesh(vertices=vertices, faces=inverse.reshape(-1, 3), process=False)
    if not mesh.is_watertight or not mesh.is_winding_consistent or not mesh.is_volume:
        raise ValueError(f"STL is not an oriented closed volume: {destination}")
    if len(mesh.split(only_watertight=False)) != 1:
        raise ValueError("STL has multiple disconnected components")
    bounds = np.array(B.bounds(shape)).reshape(2, 3)
    if not np.allclose(mesh.bounds, bounds, rtol=0, atol=0.011):
        raise ValueError("STL/BREP bounds differ by more than mesh deflection")
    brep_volume = B.volume(shape)
    relative_error = abs(mesh.volume - brep_volume) / brep_volume
    if relative_error > 0.001:
        raise ValueError("STL/BREP volume error exceeds 0.1%")
    return {"triangles": len(triangles), "watertight": bool(mesh.is_watertight),
            "consistent_winding": bool(mesh.is_winding_consistent), "connected_components": 1,
            "stl_bounds_mm": mesh.bounds.tolist(), "stl_volume_mm3": float(mesh.volume),
            "brep_volume_mm3": brep_volume, "mesh_relative_volume_error": relative_error,
            "mesh_linear_deflection_mm": 0.01, "mesh_angular_deflection_rad": 0.15}


def main():
    script_sha = digest(Path(__file__))
    master = gzip.decompress((HARDWARE / "cad/MASCOT.step.gz").read_bytes())
    index = json.loads((HARDWARE / "cad/model-index.json").read_text())
    layouts = json.loads((HARDWARE / "print/layout/layout-checks.json").read_text())
    prints = json.loads((HARDWARE / "cad/print-manifest.json").read_text())
    if hashlib.sha256(master).hexdigest() != MASTER_SHA or any(
            data["source_step_sha256"] != MASTER_SHA for data in (index, layouts, prints)):
        raise ValueError("R36J master/index/layout/print hashes disagree")
    sources = {name: read_source(name, index) for name in CACHE_SHA}
    orientations = {name: verified_layout(name, layouts, prints) for name in CACHE_SHA}
    output = HARDWARE / "print/fit-coupons"
    output.mkdir(exist_ok=True)
    rows = []
    for spec in SPECS:
        source = sources[spec["source"]]
        x0, y0, z0, x1, y1, z1 = spec["crop_xyz"]
        coupon = B.common(source, B.box(x0, x1, y0, y1, z0, z1))
        if not BRepCheck_Analyzer(coupon).IsValid() or B.n_solids(coupon) != 1:
            raise ValueError("Crop must remain one valid connected solid")
        profiles = bore_profiles(coupon, spec["axis_xy"])
        if not np.allclose(profiles, bore_profiles(source, spec["axis_xy"]), rtol=0, atol=1e-7):
            raise ValueError("Cropping truncated or changed a bore wall")
        wanted = [[3.3, *spec["through_bore_z"]]]
        if spec["counterbore_z"]:
            wanted.append([7.3, *spec["counterbore_z"]])
        if not np.allclose(np.array(profiles)[:, :3], wanted, rtol=0, atol=1e-7):
            raise ValueError("Unexpected nominal joint cross-section")
        bed_area = original_bed_area(coupon, spec["bed_axis"], spec["bed_value"])
        if bed_area <= 1.0:
            raise ValueError("Crop lost the original flat print-contact face")
        source_bounds = B.bounds(coupon)
        rotation, layout_record = orientations[spec["source"]]
        transform = gp_Trsf()
        transform.SetValues(*[float(value) for row in rotation for value in [*row, 0]])
        oriented = BRepBuilderAPI_Transform(coupon, transform, True).Shape()
        oriented_bounds = B.bounds(oriented)
        translation = [-value for value in oriented_bounds[:3]]
        oriented = B.move(oriented, *translation)
        if not BRepCheck_Analyzer(oriented).IsValid() or B.n_solids(oriented) != 1:
            raise ValueError("Orientation invalidated coupon")
        destination = output / (spec["name"] + ".stl")
        validation = export_stl(oriented, destination)
        bounds = B.bounds(oriented)
        rows.append({**spec, "file": destination.name, "sha256": digest(destination),
                     "source_cache_sha256": CACHE_SHA[spec["source"]],
                     "source_excerpt_bounds_mm": source_bounds,
                     "nominal_bore_profiles_diameter_zmin_zmax_angular_span": profiles,
                     "source_bed_contact_area_mm2": bed_area, "layout_reference": layout_record,
                     "translation_after_rotation_mm": translation,
                     "print_size_mm": [bounds[i + 3] - bounds[i] for i in range(3)],
                     "brep_valid": True, "brep_solids": 1, "nominal_holes_unchanged": True,
                     "manufacturing_release": False, **validation})
        print(destination.name, rows[-1]["print_size_mm"], "valid, connected, watertight", flush=True)
    report = {"purpose": "R36J nominal standoff fit coupons only; not redesigned joints or final print parts",
              "source_step_sha256": MASTER_SHA, "generator_sha256": script_sha,
              "provenance": "Compressed master hash and index checked; explicitly pinned previously audited cache BREP hashes plus bounds/volumes checked; actual 3MF object meshes checked against production STL and rotation records.",
              "units": "mm", "scale": 1, "manufacturing_release": False,
              "strength_qualified": False, "print_orientation_qualified": False,
              "orientation_policy": "Same rigid rotation and original bed-contact face as source part's existing 3MF; translation only to coupon origin. Existing 3MF is an unsliced engineering-review layout, not a qualified printer profile.",
              "crops_add_new_outer_cut_faces": True, "holes_or_seats_resized": False,
              "printer_profile": None, "material": None, "sliced": False,
              "limitations": ["Local fit/tool access only; cannot validate complete assembly access or stiffness.",
                              "Current nominal geometry does not certify purchased hardware dimensions.",
                              "No tolerance compensation or new nut trap was introduced.",
                              "Use the intended production material/settings and compare actual hardware; do not infer load or torque capacity."],
              "files": rows}
    if digest(Path(__file__)) != script_sha:
        raise RuntimeError("Generator changed during execution")
    (output / "coupon-manifest.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
