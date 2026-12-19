"""Bound the arrival candidate's C1 screw/body overlap to its design shank.

Preflight runs against the explicitly hash-bound baseline C1 sensor caches.
The independent two-module verifier calls check_shapes() again using every
actual shape re-imported from the complete candidate STEP, including CHEST.
This is nominal envelope containment, not thread or physical-fit qualification.
"""
from pathlib import Path
import hashlib
import json

import cadlib as B
from audit_motor_mount import read_checked
from prototype_c1_screw_mount import CACHE_SHA, HOLES, tilted
from OCP.BRepCheck import BRepCheck_Analyzer

CAD = Path(__file__).resolve().parents[1]
BASE_SHA = "a981a0133f095adbbbda7b63b49c813b758cbc05c84323756cb8e1839a5234f7"
INDEX_SHA = "0a4fa541e46027846d09c2a4c90ccb7bc0a37d77fa84ddc7f54ba20f41d7dcb2"
MODULES = {"HEAD": 0, "CHEST": 150, "ABDOMEN": 300}
EPS = .001


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def expected_shapes():
    screws, allowances = {}, {}
    for module, dx in MODULES.items():
        for number, (x, y) in enumerate(HOLES, 1):
            name = f"{module}_C1_M2p5x6_DESIGN_REF_{number}"
            screws[name] = B.move(tilted(B.fuse(B.cylz(x, y, 72, 1.25, 6),
                                               B.cylz(x, y, 69.5, 2.5, 2.5))), dx=dx)
            allowances[name] = B.move(tilted(B.cylz(x, y, 75, 1.25, 3)), dx=dx)
    return screws, allowances


def check_shapes(shapes, source_description, source_sha256):
    expected, allowances = expected_shapes()
    rows = []
    for name, target in expected.items():
        actual = shapes[name]
        sensor_name = name.split("_", 1)[0] + "_C1_BODY_OEM"
        sensor = shapes[sensor_name]
        if not all(BRepCheck_Analyzer(s).IsValid() for s in (actual, sensor, target, allowances[name])):
            raise ValueError("Invalid C1 screw/sensor/allowance BREP")
        difference = B.volume(B.cut(actual, target)) + B.volume(B.cut(target, actual))
        common = B.common(actual, sensor)
        outside = B.cut(common, allowances[name])
        common_volume = max(0., B.volume(common))
        outside_volume = max(0., B.volume(outside))
        rows.append({"screw": name, "sensor": sensor_name,
                     "actual_vs_expected_symmetric_difference_mm3": difference,
                     "screw_sensor_common_volume_mm3": common_volume,
                     "common_outside_3mm_shank_allowance_mm3": outside_volume,
                     "pass": difference <= EPS and outside_volume <= EPS})
    return {"source": source_description, "source_sha256": source_sha256,
            "generator_sha256": sha(Path(__file__)), "screw_sensor_pairs": len(rows),
            "allowed_region": "Each screw's tilted nominal radius1.25mm cylinder, local z75..78; maximum3mm insertion. Head and remaining shank are excluded.",
            "volume_threshold_mm3": EPS, "rows": rows,
            "pass_nominal_containment": len(rows) == 12 and all(row["pass"] for row in rows),
            "manufacturing_release": False, "physical_fit_pass": False,
            "scope": "Only nominal solid overlap containment and expected design-screw geometry. Does not certify purchased screw head form, thread clearance, actual insertion depth or sensor internals."}


def main():
    paths = [Path(__file__), CAD / "source/prototype_c1_screw_mount.py", CAD / "model-index.json", CAD / "MASCOT.step"]
    paths += [CAD / "cache" / (module + "_C1_BODY_OEM.brep") for module in MODULES]
    hashes = {str(path.relative_to(CAD)): sha(path) for path in paths}
    if hashes["model-index.json"] != INDEX_SHA or hashes["MASCOT.step"] != BASE_SHA:
        raise ValueError("Baseline source hashes differ")
    index = json.loads((CAD / "model-index.json").read_text())
    shapes, _ = expected_shapes()
    for module in MODULES:
        name = module + "_C1_BODY_OEM"
        if hashes["cache/" + name + ".brep"] != CACHE_SHA[name]:
            raise ValueError("Sensor cache does not match fixed C1 prototype input")
        shapes[name] = read_checked(name, index)
    report = check_shapes(shapes, "Design screw preflight against fixed baseline sensor cache; candidate STEP has NOT yet been read by this preflight", BASE_SHA)
    report["input_sha256"] = hashes
    report["candidate_STEP_verified"] = False
    for relative, expected in hashes.items():
        if sha(CAD / relative) != expected:
            raise ValueError("Input changed during C1 engagement check")
    out = CAD / "prototypes/arrival-c1-engagement-check"
    out.mkdir(exist_ok=True)
    (out / "preflight.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({"pass": report["pass_nominal_containment"], "pairs": report["screw_sensor_pairs"],
                      "max_outside_mm3": max(row["common_outside_3mm_shank_allowance_mm3"] for row in report["rows"])}))
    if not report["pass_nominal_containment"]:
        raise RuntimeError("C1 engagement containment failed")


if __name__ == "__main__":
    main()
