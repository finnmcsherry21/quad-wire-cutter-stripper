# Quad wire cutter + stripper

A small 3D-printed machine that holds four wires, cuts one to a set length and strips 10 to 20 mm off both ends. It handles 26 to 16 AWG with no blade swap.

![Overview](renders/assembly_iso.png)

**Status:** CAD and hand calculations only. Nothing has been printed, wired or run.

| | |
|---|---|
| Size | 148 x 120 x 120 mm, plus the breadboard |
| Wire | 26 to 16 AWG, 1.0 to 3.0 mm over the insulation |
| Strip length | 10 to 20 mm, each end |
| Shortest finished wire | 54 mm with 10 mm strips, 74 mm with 20 mm strips |
| Print | 2 Bambu P2S plates, about 174 g PLA, about 7 h 11 min, no supports |
| Parts to buy | $28.85 before shipping and tax ([BOM](BOM.md)) |

## How it works

- **Selector:** a sliding shuttle carries four wires in open grooves and lines one up with a single feed wheel. The wires never merge, so there is no funnel to jam.
- **Cut and strip head:** each jaw holds two segments of an 18 mm snap-off blade. Their 120 degree corners meet to form a 90 degree V. One servo turns a cam that closes both jaws: partway to score, all the way to cut.
- **Pull-back wheel:** a second copy of the feed module sits after the blades. It strips the end that the first wheel can no longer reach.

## Strip cycle

Positions are along the wire, with the blades at 0 and + downstream.

1. Shuttle lines up the wire. The first pinch closes.
2. **Leading end:** feed the tip to +1 bite. Close to the strip gap. Pull back 3 mm more than the bite. Open, and the scrap drops. Repeat until the strip length is reached.
3. Feed until the insulation is past the second wheel (+30 mm). Close the second pinch. Feed to the finished length.
4. **Cut.** Both wheels hold the wire.
5. First wheel pulls the supply back to -25 mm, inside the shuttle.
6. **Trailing end:** the second wheel backs the piece up by 1 bite. Close to the strip gap. Pull forward 3 mm more than the bite. Open. Repeat until the strip length is reached.
7. Second wheel ejects the wire.

## Starting settings

The V gap is measured root to root. Tune it on scrap wire.

| AWG | Conductor | V gap | Cam servo angle | Bite |
|---|---|---|---|---|
| 26 | 0.48 mm | 0.79 mm | 107 deg | 10 mm |
| 24 | 0.61 mm | 0.98 mm | 100 deg | 10 mm |
| 22 | 0.76 mm | 1.19 mm | 92 deg | 10 mm |
| 20 | 0.92 mm | 1.41 mm | 84 deg | 10 mm |
| 18 | 1.20 mm | 1.81 mm | 69 deg | 5 mm |
| 16 | 1.50 mm | 2.23 mm | 52 deg | 5 mm |

## ESP32 pins

| Pin | Use | Pin | Use |
|---|---|---|---|
| 25 / 26 | Feed STEP / DIR | 18 | Jaw servo |
| 27 / 23 | Pull-back STEP / DIR | 19 | Selector servo |
| 13 | Both A4988 ENABLE | 21 / 22 | Feed / pull-back pinch servo |
| 32 / 33 | Start / wire select | 4 | Stop |

Power: 12 V battery, 5 A fuse, both A4988 drivers and two LM2596 boards (6.0 V jaw servo, 5.2 V small servos). USB powers the ESP32. All grounds join. No firmware is included yet.

## Check before printing everything

- Print the coupon first: blade pocket, pin bores, insert holes and small-servo window.
- Measure the blade segment: 12.5 mm long, 17.7 to 18 mm wide, 0.5 mm thick, 60 degree snap angle. Shim a narrower blade with tape.
- Measure the NEMA 17 shaft. It needs to be at least 20 mm long.
- The blades are exposed. Unplug the battery before reaching in. The stop button only stops the signals.

Margins and assumptions are in [FORCES.md](analysis/FORCES.md). The overlap check is in [interference_report.txt](analysis/interference_report.txt).
