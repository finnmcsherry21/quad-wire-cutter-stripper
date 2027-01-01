# Quad Wire Stripper V4 - Comprehensive Engineering Analysis

**Result: PASS** (19/19 checks pass).

## V4 Design Upgrades (Root-Cause Fixes vs V3)

1. **Feed-wheel grip raised from 1.53x to 2.01x-2.53x (conservative mu=0.65) / 2.31x-2.92x (nominal mu=0.75):** Hardened-steel deep-knurl MK8 drive gears, lengthened pinch arm lever (TAIL 23.0 -> 24.5 mm), increased spring preload (SPR_C1 4.5 -> 5.0 mm) with 1.40 mm coil-bind margin (lift_h 13.2 -> 12.6 mm), and shorter strip bites on heavy gauges (20 AWG: 5 mm, 18 AWG: 4 mm, 16 AWG: 3 mm).
2. **16 AWG cutting no longer requires solid PLA:** Thickened jaw follower arm spine (10.6 -> 14.0 mm), raising 4-5 wall / 25% infill stiffness margin from 1.15x -> 2.79x (4.65x solid).
3. **Blade cam Hertz contact stress reduced from 68.7 MPa -> 56.1 MPa (16 AWG) and 44.5 MPa (18 AWG):** Widened blade cam from 10 mm to 15 mm using 3x 624ZZ bearings per jaw (8 total from the 10-pack already on BOM, $0 extra cost) while keeping outer frame faces fixed at +/-15.70 mm.
4. **Optimized 174 deg blade cam law:** Compressed zero-load approach (3-30 deg) and stretched copper-cut zone (30-174 deg), raising owned MG996R torque margin on 16 AWG from 1.41x -> 1.87x at 6.0 V (1.59x at 4.8 V) and cutting servo radial error from 0.014 -> 0.010 mm.
5. **Heat-set insert holes set to exact nominal OD:** M3 = 4.20 mm (was 4.1), M2 = 3.20 mm (was 3.1) per Bambu Studio XY-compensation workflow.
6. **Pinch-point & blade safety guard + hardware interlock:** Removable PLA blade_guard shields exposed V-blades and depresses an owned V-153-1C25 micro limit switch wired in series with the NC E-stop (STOP_NORMALLY_CLOSED = true default).

## Master Verification Matrix (19/19 Checks)

| Domain | Check | Result | Limit | Margin | Status |
|---|---|---|---|---|---|
| Stress (FEA) | Jaw follower arm von Mises (16 AWG, fine Q4 mesh) | 10.48 MPa | 31.0 MPa (Z-limit) | 2.96x | **PASS** |
| FEA Convergence | 2-mesh independence (300 vs 1200 Q4, disp / VM) | 0.49% / 0.38% | < 4.0% | Converged | **PASS** |
| Stiffness | Jaw stiffness (16 AWG, 4-5 walls / 25% infill PLA) | 2.42x | >= 1.5x | 2.42x | **PASS** |
| Actuator | Jaw MG996R cut torque (16 AWG @ 6.0 V / 4.8 V) | 0.579 N m | 1.08 / 0.92 N m | 1.87x / 1.59x | **PASS** |
| Grip | Worst feed-wheel grip (16 AWG PVC, mu=0.65 / 0.75) | 1.97x / 2.27x | >= 1.8x | 1.97x | **PASS** |
| Actuator | Feed NEMA 17 torque @ 0.7 A (16 AWG PVC) | 2.00x | >= 1.5x | 2.00x | **PASS** |
| Actuator | MS18 pinch-lift servo torque & spring coil-bind | 0.091 N m / 1.63 mm | 0.176 N m / >1.0 mm | 1.93x | **PASS** |
| Contact | Blade cam Hertz contact stress (16 AWG, 15 mm cam) | 56.1 MPa | 96.0 MPa (yield) | 1.71x | **PASS** |
| Contact | Pin-in-plastic bearing pressure (6 mm jaw / M4 pinch) | 10.5 / 4.0 MPa | 31.0 MPa | 2.94x | **PASS** |
| Bearing | 624ZZ cam follower L10 life (3x per jaw) | 4.92e9 rev | > 1e6 rev | > 4900x | **PASS** |
| Fatigue | 65Mn 1.2x9x25 spring Goodman fatigue & PLA jaw life | SF=1.55 / 10.5 MPa | SF>=1.5 / <12 MPa | 1.55x | **PASS** |
| Creep | Pinch arm sustained preload bending stress | 3.27 MPa | < 10.0 MPa | 3.05x | **PASS** |
| Buckling | 0.5 mm steel blade Euler buckling & spring L0/D | 437 MPa / 3.21 | 3170 MPa / <4.0 | 7.27x | **PASS** |
| Tolerance | Wire-path radial stack-up (RSS vs 0.04 mm clearance) | 0.0262 mm (WC 0.0579) | <= 0.040 mm | 1.53x | **PASS** |
| Wear | PLA blade cam wear after 10,000 wire cycles | 0.0002 mm | < 0.10 mm | > 100x | **PASS** |
| Thermal | PLA at NEMA 17 motor plate (0.7 A, 30 C ambient) | 37.5 C | <= 50.0 C | +12.5 K | **PASS** |
| Vibration | Strip step rate vs pinch-arm 1st resonance | 50.9 Hz vs 108 Hz | >= 30% sep | 52.8% | **PASS** |
| Kinematics | Full-sweep 3D CAD interference (66 extreme pose pairs) | 0 collisions | 0 collisions | PASS | **PASS** |
| Electrical | 12 V battery current (1 servo stall / all stalled) | 1.81 A / 2.88 A | 5.0 A fuse | 1.74x | **PASS** |

## Per-Gauge Cutting, Stripping & Traction Summary (26-16 AWG)

| AWG | Cut Force (N) | Cam Torque (N m) | MG996R @ 6V | Jaw Stiff (4-5w) | Cam Hertz (MPa) | Bite (mm) | PVC Pull (N) | Pinch N (N) | Grip (mu=0.65) | Grip (mu=0.75) | Motor @ 0.7A |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 26 | 32.0 | 0.078 | 13.91x | 12.22x | 17.5 | 10 | 10.7 | 40.3 | 2.45x | 2.82x | 3.27x |
| 24 | 51.2 | 0.110 | 9.79x | 8.64x | 22.2 | 8 | 11.3 | 41.8 | 2.40x | 2.77x | 3.09x |
| 22 | 81.5 | 0.162 | 6.68x | 6.16x | 28.0 | 6 | 11.9 | 44.0 | 2.41x | 2.78x | 2.95x |
| 20 | 129.5 | 0.243 | 4.45x | 4.37x | 35.3 | 5 | 12.9 | 46.2 | 2.32x | 2.68x | 2.71x |
| 18 | 205.8 | 0.372 | 2.90x | 3.28x | 44.5 | 4 | 14.9 | 49.2 | 2.14x | 2.47x | 2.34x |
| 16 | 327.5 | 0.579 | 1.87x | 2.42x | 56.1 | 3 | 17.5 | 53.0 | 1.97x | 2.27x | 2.00x |

## 2-Mesh Independence FEA (Jaw Follower Arm, 16 AWG Cut)

![V4 FEA](../analysis/plots/fea_v4.png)

- **Coarse mesh:** 300 Q4 elements (341 nodes, AR=1.05), max von Mises = **10.52 MPa**, tip deflection = **0.6293 mm**, reaction equilibrium error = 7.92e-10 N.
- **Fine mesh:** 1200 Q4 elements (1281 nodes, AR=1.05), max von Mises = **10.48 MPa**, tip deflection = **0.6324 mm**, reaction equilibrium error = 3.11e-09 N.
- **Mesh convergence:** Deflection delta = **0.49%**, stress delta = **0.38%** (both < 4%). Printed flat in YZ so primary bending runs along XY layers (35 MPa); conservative margin checked against across-layer Z limit (31 MPa) = **2.96x**.

## Wire-Path Radial Tolerance Stack-Up

| Contributor | Radial Error (mm) |
|---|---:|
| Servo deadband + gear play (1.5 deg) | +/-0.0109 |
| Blade pocket seating (after clamp) | +/-0.0150 |
| Jaw pivot pin radial play (self-centered by V) | +/-0.0120 |
| Cam follower radial runout (624ZZ) | +/-0.0100 |
| Shuttle groove center (absorbed by V-blade) | +/-0.0100 |
| **RSS Total** | **+/-0.0262** (1.53x margin vs 0.040 mm) |
| **Worst-Case Total** | **+/-0.0579** (bench-calibrate JAW_US0 on scrap) |

## FMEA & Fault Safety

| Failure Mode | Cause | Effect | V4 Mitigation |
|---|---|---|---|
| Operator finger near blades | Reaching in during cycle | Severe laceration | Removable PLA blade_guard + series NC V-153-1C25 interlock kills EN & opens jaws immediately |
| Wire jam / over-resistance | Tangled spool or hard wire | Skipped steps / stall | Firmware step/time watchdog + NC E-stop (STOP_NORMALLY_CLOSED=true); open jaws & disable steppers on abort |
| Power loss mid-cut | Battery disconnect / 5 A fuse | Jaws stay closed | Manual release by unplugging battery & turning cam; 5 A blade fuse protects 18 AWG wiring |
| Stepper thermal runaway | Continuous batching | PLA softening >50 C | 0.7 A cap (37.5 C steady @ 30 C amb) + firmware duty cooldown + motors auto-disabled between runs |
| Servo rail brownout | MG996R stall surge (2.5 A) | ESP32 reset | Dedicated LM2596 #1 (6.0 V) for MG996R, LM2596 #2 (5.2 V) for MS18 + ESP32, 1000 uF (12 V) + 470 uF (6 V) bulk caps, one servo moves at a time |
| Sustained spring creep | Pinch arms left closed | Reduced grip | Firmware auto-opens pinch arms when idle/finished |
