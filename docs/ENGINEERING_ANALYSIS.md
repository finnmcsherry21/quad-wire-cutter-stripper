# Engineering analysis

Calculated, not measured. Nothing has been printed, wired or run. Scripts: [`analysis/forces.py`](../analysis/forces.py) (cut and strip forces) and [`analysis/engineering.py`](../analysis/engineering.py) (everything else). No FEA was run.

## Result

26 to 18 AWG has comfortable margin. **16 AWG works only if the two jaws and the cam are printed solid.** At 25 % infill the jaws flex so much that the blades nearly stall before closing.

| Check | Result | Limit | Verdict |
|---|---|---|---|
| Jaw stiffness, 16 AWG | 1.15x at 25 % infill, 1.92x solid | 1.5x | **Print solid** |
| Jaw stiffness, 18 AWG | 1.56x at 25 % infill, 2.59x solid | 1.5x | OK |
| Jaw servo torque, 16 / 18 AWG | 1.4x / 2.2x on the lower 4.8 V rating | 1.5x | 16 AWG is tight |
| Cam contact pressure, 16 AWG | 69 MPa | about 96 MPa for first yield | 1.4x, inspect it |
| Blade bending, 16 AWG | 462 MPa | about 1,800 MPa | OK |
| Blade buckling | 3,170 MPa to buckle, 437 MPa applied | | OK |
| Jaw bending stress, 16 AWG | 14 MPa | about 30 MPa across layers | OK |
| Jaw pivot pin pressure | 10 MPa | about 30 MPa | OK |
| Feed wheel grip, worst case | 1.5x at 20 and 16 AWG PVC | 1.5x | Tight, bench-test |
| Motor torque at 0.7 A, worst case | 1.7x at 16 AWG PVC | 1.5x | OK |
| Blade position error | 0.014 mm from servo deadband and play | 0.04 mm clearance to the copper | 2.9x |
| Motor case, held in a 30 °C room | 37 °C at 0.7 A, 45 °C at 1.0 A | 57 °C PLA | OK |
| Battery current | 1.8 A with the jaw servo stalled, 2.7 A with everything stalled | 5 A fuse | OK |
| Jaw servo regulator | 2.5 A for a moment at stall, 2.6 W lost | 2 A continuous | Short bursts only |
| Guide groove wear after 10,000 wires | about 0.02 mm | 0.2 mm | OK |
| Time per 100 mm wire, 10 mm strips | 17 to 22 s | | About 1,500 wires per battery charge |

## Changes made

- **The strip sequence was wrong for two or more bites.** The README said to pull back one bite plus 3 mm. On the second bite that leaves the slug hanging on the bare wire. This affects every 18 and 16 AWG strip and any strip over 10 mm. The wire end now pulls all the way past the blades each time.
- **Firmware now exists:** [`firmware/quad_wire_stripper`](../firmware/quad_wire_stripper). It has the settings table, stop button handling, minimum-length check and a serial console for tuning.
- **Jaws and cam: 100 % infill.** The three solid parts weigh about 69 g together. Set this yourself when slicing; the 3MF does not carry it.
- **Motor current is 0.7 A** (`Vref` 0.56 V with R100 resistors), and the motors switch off between runs.
- **Strip at 8 mm/s, feed at 40 mm/s.** This keeps motor steps (51 and 255 Hz) away from the pinch arm resonance near 105 Hz. Strip speeds of 12 to 21 mm/s sit inside the resonance band.
- **One servo moves at a time,** so start-up currents do not add up.

The sequence passes 1,050 simulated cases: every gauge, 10 to 20 mm strips, minimum length to 2 m, and stops at each point in a cycle. The firmware compiles on ESP32 core 4.0.0. It has not run on a board.

## Cutting

![Cutting margin](../analysis/plots/cutting.png)

Left: as the V closes, the remaining copper pushes back (black). The cam closes 0.33 mm past the meeting point, and the jaws act as springs. If a jaw line drops below the black curve, the blades stop short.

## Stripping and vibration

![Stripping margin and vibration](../analysis/plots/stripping_and_vibration.png)

## Watch out for

- **Hard or tinned wire.** The numbers use soft copper at 250 MPa. At 400 MPa, 16 AWG falls below 1x on servo torque (0.9x). Do not cut steel or solid hard-drawn wire.
- **Off-centre insulation.** The 0.04 mm clearance assumes the copper is centred. On cheap wire it often is not, so look for nicked strands.
- **Grip is the weakest guess.** It assumes a friction coefficient of 0.7. If the wheel slips, use shorter bites before adding spring force.
- **The stop button is a signal, not a power cut.** Pull the battery before reaching in. A normally closed switch is safer; the firmware supports it with `STOP_NORMALLY_CLOSED`.
- **Shared parts.** This uses your only ESP32 DevKit and both NEMA 17 motors, which the desktop scanner also needs.

## Assumptions

- PLA modulus 1,650 MPa at 25 % infill and 2,750 MPa solid. Jaws are treated as cantilevers from the pivot; screw and pin give are ignored.
- Jaw servo stall torque 0.92 N·m at 4.8 V and 1.08 N·m at 6 V. Margins use the lower one.
- Motor: 0.25 N·m usable at 1 A, 1.5 ohm. Label not read.
- Pinch arm mass is estimated, so its resonance could be off by 30 % (the shaded band).
- Wear rate 5 × 10⁻⁵ mm³ per N·m for dry PLA.

## Run it again

```bash
python analysis/engineering.py
g++ -std=c++17 -o /tmp/ct tests/cycle_test.cpp && /tmp/ct
```
