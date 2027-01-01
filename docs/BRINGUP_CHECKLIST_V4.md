# First-Power-On & Bring-Up Checklist — Quad Wire Stripper V4

**SAFETY FIRST:** Do **NOT** install the 4 carbon-steel snap-off blades until Steps 1–7 pass completely. Always unplug the 12 V battery before reaching near the blades.

## 1. Mechanical & Coupon Verification (Power OFF)
- [ ] Print `P_coupon_V4` and verify M3×6×4.2 inserts, M2×4×3.2 inserts, 6 mm dowel pin, and M4 clearance fits.
- [ ] Press heat-set inserts flush with soldering iron at 225 °C (PLA).
- [ ] Assemble frame, thickened jaws, 15 mm 3×624ZZ cam followers, pinch arms with 1.2×9×25 mm springs, and removable `blade_guard`.
- [ ] Verify smooth hand motion of jaws, pinch arms, and 4-lane shuttle with zero binding.
- [ ] Confirm `V-153-1C25` micro limit switch clicks closed when `blade_guard` is bolted on, and opens when removed.

## 2. Electrical Pre-Power Checks (Battery Disconnected)
- [ ] Continuity check: confirm NO short between +12 V lever bus and GND lever bus.
- [ ] Verify 5 A ATO blade fuse is installed in the inline fuse holder near the battery positive lead.
- [ ] Verify 1000 µF 25 V bulk capacitors are connected with correct polarity across 12 V rail and 6 V rail.
- [ ] Verify common GND star links between 12 V GND, LM2596 #1/#2 GND, A4988 GND, and ESP32 GND.
- [ ] Verify NC E-stop button and NC `V-153-1C25` blade-guard interlock are wired in series to `GPIO 4` and GND.

## 3. Voltage Rail & Driver Calibration (Motors & Servos Unplugged)
- [ ] Connect 12 V battery. Measure **TP1 (+12 V)** = 11.5–12.6 V.
- [ ] Adjust **LM2596 #1** potentiometer until **TP3 = 6.00 V ± 0.05 V** (MG996R jaw servo rail).
- [ ] Adjust **LM2596 #2** potentiometer until **TP4 = 5.20 V ± 0.05 V** (MS18 servo rail).
- [ ] Set both **A4988** current trim pots (**TP5 Vref**) to **0.56 V** (0.70 A/coil with R100 sense resistors -> keeps NEMA 17 plates ≤ 37.5 °C).
- [ ] Unplug 12 V battery before connecting motors and servos!

## 4. Firmware Flash & Interlock Test (No Blades Fitted)
- [ ] Flash `firmware/quad_wire_stripper/quad_wire_stripper.ino` (ESP32 DevKit V1, Arduino-ESP32 4.x).
- [ ] Open Serial Monitor at 115200 baud. Confirm startup banner prints and steppers remain unpowered (`EN = HIGH`).
- [ ] Remove `blade_guard` (or press NC E-stop) and send `jaw 40` — confirm machine refuses to move and stays stopped.
- [ ] Re-seat `blade_guard`, connect 12 V battery, and test `jaw 0`, `jaw 90`, `jaw 174`, `pinch 0`, `pinch 1`, `lane 1..4`, and `feed 50`.
- [ ] Verify positive `feed 50` moves wire downstream (+X); flip `UP_REVERSE` / `DN_REVERSE` in firmware if reversed.

## 5. Blade Installation & Scrap Wire Calibration
- [ ] Unplug 12 V battery. Install 4 snap-off blade segments into jaw pockets and tighten `clamp_bar` M3×8 screws.
- [ ] Re-seat `blade_guard` and reconnect 12 V battery.
- [ ] Run one 100 mm test strip on scrap 22 AWG PVC (`awg 22`, `strip 10`, `length 100`, `run`). Inspect stripped strands under light for nicks; fine-tune `JAW_US0` (±10 µs) or `FEED_TRIM` as needed.
- [ ] Test 16 AWG PVC (3 mm bites) and verify clean cut, zero wheel slip, and motor plate temperature < 45 °C after 10 consecutive wires.
