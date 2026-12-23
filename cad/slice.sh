#!/bin/bash
# Test-slice both plates and record grams and time.
cd "$(dirname "$0")/../print"; python3 - <<'P'
import subprocess, re, json
g, t = [], []
for f in ("plate1_base_and_frames", "plate2_jaws_and_mechanism"):
    o = f"../build_cache/{f}.gcode"; subprocess.run(["prusa-slicer", "--export-gcode", "--load", "slice_check.ini", "-o", o, f+".3mf"], check=True, capture_output=True)
    s = open(o).read(); g.append(float(re.search(r"total filament used \[g\] = ([\d.]+)", s)[1])); t.append(re.search(r"printing time \(normal mode\) = (.*)", s)[1])
    assert "support_material = 0" in s
json.dump(dict(g=g, t=t), open("../analysis/slice.json", "w")); print(g, t)
P
