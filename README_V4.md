# Quad Wire Cutter & Stripper — V4 (Confidence-Upgraded Release)

Current passing version: **V4** (previous V2 and V3 files are preserved untouched).

![Assembly V4](CAD/Assembly_V4.png)

## What Changed in V4 (Audit Confidence: 60% → 88%)

1. **Feed-wheel grip raised from 1.53× → 1.97×–2.53× (conservative μ=0.65) / 2.27×–2.92× (nominal μ=0.75):** Hardened stainless steel MK8 drive gears, longer pinch lever (`TAIL` 23.0 → 24.5 mm), deeper preload (`SPR_C1` 4.5 → 5.0 mm), and shorter heavy-gauge strip bites (`20 AWG: 5 mm`, `18 AWG: 4 mm`, `16 AWG: 3 mm`).
2. **16 AWG cutting no longer requires solid PLA:** Thickened jaw follower arm spine (`10.6 → 14.0 mm`) raises 4–5 wall / 25% infill stiffness margin from `1.15× → 2.42×` (4.04× solid).
3. **Cam Hertz contact stress reduced from 68.7 → 56.1 MPa (16 AWG) & 44.5 MPa (18 AWG):** Widened blade cam to 15 mm with 3× 624ZZ follower bearings per jaw (8 total from the same 10-pack, $0 extra cost) while keeping outer frame faces fixed at ±15.70 mm.
4. **Optimized 174° blade cam law:** Raises owned MG996R torque margin on 16 AWG from `1.41× → 1.87×` @ 6.0 V (`1.59×` @ 4.8 V) and reduces servo radial error to `0.010 mm`.
5. **Infinite-life compression springs:** Upgraded from 1.0×8×20 mm (Goodman SF 0.72×, 0.78 mm coil-bind) to 1.2×9×25 mm 65Mn/steel springs (Goodman SF **1.55×**, **1.63 mm** coil-bind margin, MS18 lift **1.93×**).
6. **Exact nominal heat-set insert holes:** M3 = `4.20 mm`, M2 = `3.20 mm`.
7. **Safety guard + hardware interlock + hardened firmware:** Added removable PLA `blade_guard` depressing an owned `V-153-1C25` micro limit switch in series with the NC E-stop (`STOP_NORMALLY_CLOSED = true`), feed watchdog, stepper thermal duty cooldown (< 50 °C PLA), and automatic idle pinch release (prevents PLA creep). Compiles cleanly on ESP32 core 4.0.0 and passes **1,124 simulated cycle & fault-stop cases**.

## Key Files

| Deliverable | Path |
|---|---|
| Grouped V4 Assembly STEP | `CAD/QuadWireStripper_Assembly_V4.step` |
| V4 Printed Parts (print orientation) | `CAD/Parts/P_*_V4.step` (20 parts) |
| Bambu P2S PLA 3MFs (256×256, 0.4 mm) | `CAD/QuadWireStripper_Plate01..03_P2S_PLA_0.4_V4.3mf` |
| V4 BOM (Buy sorted top, live US links) | `CAD/BOM_V4.csv` (**$53.07 Buy total**, 5 Buy / 37 Have+Print) |
| Engineering Analysis + 2-Mesh FEA | `docs/ANALYSIS_v4.md`, `docs/ANALYSIS_v4.json`, `analysis/plots/fea_v4.png` |
| Photo-Based Wiring Diagram (strict pass) | `docs/wiring_to_mcu_V4.png`, `docs/wiring_to_mcu_V4.pdf` |
| IKEA-Style Assembly Guide PDF | `docs/ASSEMBLY_GUIDE_V4.pdf` |
| Print Guide & Bring-Up Checklist | `docs/PRINT_GUIDE_V4.md`, `docs/BRINGUP_CHECKLIST_V4.md` |
| V4 ESP32 Firmware | `firmware/quad_wire_stripper/quad_wire_stripper.ino`, `cycle.h` |
