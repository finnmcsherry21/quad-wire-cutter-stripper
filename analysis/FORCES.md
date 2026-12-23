# Force and torque check

Hand calculations on the CAD geometry. Material strengths, grip and motor torque are assumptions listed at the top of `forces.py`. Nothing here is measured yet.

| AWG | Conductor mm | Cut force N | Blade servo N m | Cut margin | V gap at strip mm | Servo angle | Bite mm |
|---|---|---|---|---|---|---|---|
| 26 | 0.48 | 32 | 0.09 | 10.5x | 0.79 | 107 deg | 10 |
| 24 | 0.61 | 51 | 0.12 | 7.4x | 0.98 | 100 deg | 10 |
| 22 | 0.76 | 82 | 0.18 | 5.0x | 1.19 | 92 deg | 10 |
| 20 | 0.92 | 130 | 0.27 | 3.3x | 1.41 | 84 deg | 10 |
| 18 | 1.20 | 206 | 0.42 | 2.2x | 1.81 | 69 deg | 5 |
| 16 | 1.50 | 328 | 0.65 | 1.4x | 2.23 | 52 deg | 5 |

| AWG | Jacket | OD mm | Pull per bite N | Pinch N | Grip N | Grip margin | Motor margin | Pull if stripped 20 mm in one go N |
|---|---|---|---|---|---|---|---|---|
| 26 | PVC | 1.30 | 10.7 | 34 | 24 | 2.2x | 4.7x | 16 |
| 26 | silicone | 1.50 | 5.7 | 36 | 26 | 4.4x | 8.7x | 8 |
| 24 | PVC | 1.42 | 12.6 | 36 | 25 | 2.0x | 4.0x | 19 |
| 24 | silicone | 1.60 | 6.6 | 38 | 26 | 4.0x | 7.6x | 9 |
| 22 | PVC | 1.60 | 15.1 | 38 | 26 | 1.7x | 3.3x | 24 |
| 22 | silicone | 1.70 | 7.5 | 39 | 27 | 3.6x | 6.7x | 11 |
| 20 | PVC | 1.78 | 18.0 | 39 | 28 | 1.5x | 2.8x | 28 |
| 20 | silicone | 1.80 | 8.6 | 40 | 28 | 3.2x | 5.8x | 13 |
| 18 | PVC | 2.03 | 16.3 | 42 | 29 | 1.8x | 3.1x | 36 |
| 18 | silicone | 2.30 | 8.8 | 45 | 32 | 3.6x | 5.7x | 17 |
| 16 | PVC | 2.34 | 20.9 | 45 | 32 | 1.5x | 2.4x | 46 |
| 16 | silicone | 3.00 | 12.1 | 53 | 37 | 3.0x | 4.1x | 23 |

- Follower load at 16 AWG: 229 N per jaw. Line contact on the PLA cam: 69 MPa peak. Grease the cam and inspect it.
- Pivot pin bearing stress in the frame plates: 10.3 MPa. Jaw bending stress: 14 MPa.
- Pinch lift torque: 0.102 N m, 1.7x margin on an MS18. Spring squeeze at full lift: 10.2 mm of 20 mm.
- Feed resolution: 9.8 um per 1/16 step. V-gap change near the strip settings: 0.026 mm per servo degree.
- Shortest finished wire: 54 mm with 10 mm strips, 74 mm with 20 mm strips.
