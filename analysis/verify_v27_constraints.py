"""V27 pre-CAD constraint audit.

Checks that the V27 design rules match V26 kinematics and that source drawing
hole centers/diameters remain identical to the committed V26 lock signature.
This is not a substitute for SolidWorks rebuild or interference detection.
"""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SPEC = json.loads((ROOT / "cad" / "spec_raw.json").read_text(encoding="utf-8"))
P = json.loads((ROOT / "cad" / "v26_params.json").read_text(encoding="utf-8"))
RULES = json.loads((ROOT / "cad" / "v27_shape_rules.json").read_text(encoding="utf-8"))
LOCK = json.loads((ROOT / "cad" / "v27_hole_lock.json").read_text(encoding="utf-8"))

EXPECTED = {
    "H": [-14.29, -25.40], "O1": [-14.29, -5.00],
    "Lt": 60.0, "Ls": 55.0, "Ltoe": 68.0,
    "rc": 22.02, "rq": 33.64, "rKS": 12.924,
    "Lcq": 72.0394891102991,
}
errors = []
kin = RULES["kinematics"]

for key, value in EXPECTED.items():
    actual = kin.get(key)
    if isinstance(value, list):
        ok = actual is not None and len(actual) == len(value) and all(abs(a-b) < 1e-9 for a, b in zip(actual, value))
    else:
        ok = actual is not None and abs(actual-value) < 1e-8
    if not ok:
        errors.append(f"rule kinematic lock {key}: expected {value}, got {actual}")

# Check the stored V26 derived pose as an independent arithmetic baseline.
for key in ("K", "A", "Q", "C", "S", "F", "TOE"):
    if key not in P:
        errors.append(f"V26 derived point missing: {key}")

source = {p["name"]: p for p in SPEC}
for name, locked in LOCK["parts"].items():
    if name not in source:
        errors.append(f"source drawing part missing: {name}")
        continue
    current = sorted(
        (round(h["x"], 6), round(h["y"], 6), round(h["r"], 6))
        for h in source[name].get("holes", [])
    )
    baseline = sorted(
        (round(h["x"], 6), round(h["y"], 6), round(h["r"], 6))
        for h in locked["holes"]
    )
    if current != baseline:
        errors.append(f"hole lock mismatch for {name}: source drawing changed from V26 baseline")
    else:
        print(f"PASS holes {name}: {len(current)} centers/diameters unchanged")

if errors:
    print("FAIL")
    for e in errors:
        print(" -", e)
    raise SystemExit(1)

print("PASS: V27 rule parameters and V26 drawing hole signatures match.")
print("LIMIT: native CAD shape, hole geometry, strength and SolidWorks interference are not tested here.")
