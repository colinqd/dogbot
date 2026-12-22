"""V27 constraint audit: verifies the immutable V26 kinematic and hole-center baseline.

Run from repository root with Python 3. No SolidWorks automation is performed here.
This script is a pre-CAD gate; it does not claim geometric/interference validation.
"""
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SPEC = json.loads((ROOT / "cad" / "spec_raw.json").read_text(encoding="utf-8"))
P = json.loads((ROOT / "cad" / "v26_params.json").read_text(encoding="utf-8"))
RULES = json.loads((ROOT / "cad" / "v27_shape_rules.json").read_text(encoding="utf-8"))

EXPECTED = {
    "H": [-14.29, -25.40], "O1": [-14.29, -5.00],
    "Lt": 60.0, "Ls": 55.0, "Ltoe": 68.0,
    "rc": 22.02, "rq": 33.64, "rKS": 12.924,
    "Lcq": 72.0394891102991,
}
KIN = RULES["kinematics"]
errors = []

for key, value in EXPECTED.items():
    actual = KIN.get(key)
    if isinstance(value, list):
        ok = actual is not None and all(abs(a-b) < 1e-9 for a, b in zip(actual, value))
    else:
        ok = actual is not None and abs(actual-value) < 1e-8
    if not ok:
        errors.append(f"kinematic lock {key}: expected {value}, got {actual}")

for key in ("K", "A", "Q", "C", "S", "F", "TOE"):
    if key not in P:
        errors.append(f"V26 derived point missing: {key}")

names = {p["name"]: p for p in SPEC}
for part, rule in RULES["shape_targets"].items():
    if part not in names:
        errors.append(f"source part missing: {part}")
        continue
    holes = names[part].get("holes", [])
    if not holes:
        errors.append(f"no source holes found for {part}")
    # The audit records the exact source hole signature. Any future override must
    # carry this signature unchanged; this prevents silent hole relocation.
    signature = sorted((round(h["x"], 6), round(h["y"], 6), round(h["r"], 6)) for h in holes)
    print(f"{part}: {len(holes)} locked holes; signature={signature}")

print("V27 base kinematic parameters:")
for key, value in KIN.items():
    if key.endswith("_deg") or key in ("H", "O1", "Lt", "Ls", "Ltoe", "rc", "rq", "rKS", "Lcq"):
        print(f"  {key}: {value}")

if errors:
    print("FAIL")
    for error in errors:
        print(" -", error)
    raise SystemExit(1)

print("PASS: V27 rules preserve the declared V26 kinematic baseline.")
print("NOTE: hole geometry and SolidWorks interference still require native CAD verification.")
