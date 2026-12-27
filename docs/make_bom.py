"""BOM.md / BOM.csv from the CAD counts and the parts inventory."""
import csv, json, os, sys
R = os.path.abspath(os.path.join(os.path.dirname(__file__), "..")); sys.path.insert(0, R+"/cad")
import model as M
from collections import Counter
raw = json.load(open("/workspace/finn_inventory.json")); it = raw if isinstance(raw, list) else next(v for v in raw.values() if isinstance(v, list)); INV = {}
for i in it: INV[i["name"].lower()] = INV.get(i["name"].lower(), 0)+int(i["quantity"])
def own(*w):
    c = [(k, v) for k, v in INV.items() if all(x.lower() in k for x in w)]; assert c, w; return max(v for _, v in c)
F = Counter((d, L) for d, L, *_ in M.fasteners()); N = Counter(n[0] for n in M.nuts())
O = [("Motion", "NEMA 17 stepper", 2, own("nema 17"), "Feed and pull-back wheels"), ("Motion", "MG996R servo with disc horn", 1, own("mg996r"), "Jaw cam"), ("Motion", "MS18 micro servo with single-arm horn", 3, own("ms18"), "Wire selector, two pinch lifters"),
     ("Motion", "Dowel pin 6x30 mm", 2, own("dowel pin 6x30"), "Jaw pivots")]
use = {(2, 6): "Lids, small servos", (2, 8): "Drag screws, selector crank", (2, 12): "Cam to servo horn", (3, 8): "Motors, blade clamps, blade servo", (3, 12): "Plates to base", (4, 14): "Idler axles", (4, 20): "Cam bearing axles", (4, 25): "Pinch arm pivots", (4, 35): "Frame tie"}
for (d, L), n in sorted(F.items()): O.append(("Fasteners", f"M{d}x{L} socket head screw", n, own(f"m{d}x{L} socket"), use[(d, L)]))
for d, n in sorted(N.items()): O.append(("Fasteners", f"M{d} hex nut", n, own(f"m{d} hex nut"), {2: "Cam horn, crank pin", 3: "Trapped in the plate feet", 4: "Axles, pivots, tie"}[d]))
O += [("Fasteners", "M3x6 heat-set insert", 10, own("m3x6x4.2"), "6 in the jaws, 4 in the servo mount"), ("Fasteners", "M2x4 heat-set insert", 13, own("m2x4x3.2"), "Lids, drag screws, small servo mounts"),
      ("Electronics", "ESP32 DevKit V1", 1, own("esp32 devkit"), "Controller"), ("Electronics", "A4988 stepper driver", 2, own("stepper motor driver", "stepper"), "One per NEMA 17"), ("Electronics", "LM2596 buck converter", 2, own("lm2596"), "6.0 V jaw servo, 5.2 V small servos"),
      ("Electronics", "1000 uF 25 V capacitor", 4, own("1000 uf"), "Drivers and servo rails"), ("Electronics", "12 V battery, 5 A", 1, own("5a, 9-12.6v"), "Main power"), ("Electronics", "DC barrel jack to wires", 1, own("dc barrel"), "Battery lead"),
      ("Electronics", "Inline fuse holder + 5 A fuse", 1, own("fuse holder"), "On battery +"), ("Electronics", "1:5 lever connector", 2, own("1:5"), "12 V + and GND split"), ("Electronics", "1:4 lever connector", 2, own("1:4"), "5.2 V and GND to small servos"),
      ("Electronics", "830-point breadboard", 1, own("830"), "ESP32 and drivers"), ("Electronics", "Tactile push button", 3, own("tactile"), "Start, wire select, stop"), ("Electronics", "Dupont wires", 40, own("dupont"), "Signals"), ("Electronics", "USB-A to USB-C cable", 1, own("usb-a to usb-c"), "ESP32 power and upload")]
BUY = [("18 mm snap-off blades, 0.5 mm thick, 8 segments, 60 deg, 10 pack", "4 segments (half of one blade)", 5.45, "https://sourceabilityone.com/products/nsn6218439-heavy-duty-utility-knife-replacement-snap-off-blades-ea"),
       ("624ZZ bearing 4x13x5 mm, 10 pack", "6", 8.78, "https://www.harfington.com/products/p-1886385"),
       ("MK8-style brass feed gear, 5 mm bore, 11 mm OD, 11 mm tall, 5 pack", "2", 7.37, "https://www.harfington.com/products/p-1108003"),
       ("Compression spring, 1.0 mm wire, 8 mm OD, 20 mm long, 10 pack", "3", 7.25, "https://www.yardandfern.com/product/compression-springs-wire-dia-1mm-od-8mm-l-10-305mm-304-stainless-steel-spring/")]
bad = [o for o in O if o[2] > o[3]]; assert not bad, bad
T = sum(b[2] for b in BUY); P = json.load(open(R+"/build_cache/manifest.json"))["parts"]; S = json.load(open(R+"/analysis/slice.json"))
L = ["# Bill of materials", "", f"**Parts to buy: ${T:.2f}** before shipping and tax. Prices were listed online on December 23, 2026.", "", "## Standard parts to buy", "", "| Part | Needed | Price |", "|---|---|---|"]
L += [f"| [{a}]({u}) | {n} | ${c:.2f} |" for a, n, c, u in BUY]+["", "The spring listing covers several lengths. Pick 20 mm and check its price.", "",
  "Not found in the inventory: solder, 18-22 AWG hookup wire for motor and servo power, and a dab of plastic-safe grease for the cam. They are not in the total.", "", "## Already owned ($0)", "", "| Group | Part | Need | Own | Use |", "|---|---|---|---|---|"]
L += [f"| {g} | {a} | {n} | {o} | {u} |" for g, a, n, o, u in O]+["", "## Printed parts, PLA", "", "| Part | Qty | Size mm |", "|---|---|---|"]+[f"| {p['name']} | {p['qty']} | {' x '.join(map(str, p['dim']))} |" for p in P]
L += ["", f"Sliced total: {S['g'][0]:.0f} g on plate 1 and {S['g'][1]:.0f} g on plate 2, {sum(S['g']):.0f} g in all. PrusaSlicer estimate with P2S-like settings: {S['t'][0]} and {S['t'][1]}. No supports.", "", "Print jaw_left, jaw_right and blade_cam at 100 % infill. That adds a few tens of grams to the total above."]
open(R+"/BOM.md", "w").write("\n".join(L)+"\n")
with open(R+"/BOM.csv", "w", newline="") as f:
    w = csv.writer(f); w.writerow("status,group,item,need,own,cost_usd,use_or_link".split(","))
    for a, n, c, u in BUY: w.writerow(["buy", "Standard parts", a, n, 0, f"{c:.2f}", u])
    for g, a, n, o, u in O: w.writerow(["owned", g, a, n, o, "0.00", u])
    for p in P: w.writerow(["print", "Printed parts", p["name"], p["qty"], 0, "0.00", "PLA "+"x".join(map(str, p["dim"]))])
print("BUY", T, "PLA", S)
