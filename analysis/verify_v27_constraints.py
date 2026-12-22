"""V27 baseline comparison audit.

V26 hole signatures are a reference, not an immutable constraint. This script
reports deviations; it does not fail merely because an optimization changes
a hole. Any intended change must be listed in analysis/v27_parameter_change_log.json
and separately validated in the native CAD/kinematic workflow.
"""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SPEC = json.loads((ROOT / "cad" / "spec_raw.json").read_text(encoding="utf-8"))
LOCK = json.loads((ROOT / "cad" / "v27_hole_lock.json").read_text(encoding="utf-8"))
RULES = json.loads((ROOT / "cad" / "v27_shape_rules.json").read_text(encoding="utf-8"))

source = {p["name"]: p for p in SPEC}
print("V27 / V26 baseline hole comparison (mm):")
for name, base in LOCK["parts"].items():
    if name not in source:
        print(f"  MISSING PART: {name}")
        continue
    old = sorted((round(h["x"], 6), round(h["y"], 6), round(h["r"], 6)) for h in base["holes"])
    new = sorted((round(h["x"], 6), round(h["y"], 6), round(h["r"], 6)) for h in source[name].get("holes", []))
    if old == new:
        print(f"  UNCHANGED {name}: {len(old)} holes")
    else:
        print(f"  CHANGED {name}: baseline={len(old)} holes, current={len(new)} holes")
        print("    Baseline:", old)
        print("    Current :", new)

policy = RULES["policy"]
required = [
    "preserve_v26_as_reference",
    "prefer_zero_kinematic_change",
    "allow_minimal_link_length_changes_when_necessary",
    "allow_minimal_hole_center_changes_when_necessary",
    "require_change_log_for_all_kinematic_geometry_changes",
    "require_full_kinematic_and_interference_revalidation",
]
missing = [key for key in required if not policy.get(key)]
if missing:
    raise SystemExit("FAIL: missing/false policy flags: " + ", ".join(missing))
print("PASS: V27 allows controlled parameter optimization while retaining V26 as comparison baseline.")
print("LIMIT: this script does not solve kinematics, check strength, rebuild SolidWorks, or detect interference.")
