"""Generate IKEA-style Assembly Guide PDF for Quad Wire Stripper V4 (docs/ASSEMBLY_GUIDE_V4.pdf)."""
import pathlib
from reportlab.lib.pagesizes import letter
from reportlab.lib import colors
from reportlab.lib.units import inch
from reportlab.pdfgen import canvas

ROOT = pathlib.Path(__file__).resolve().parent.parent
OUT = ROOT / "docs" / "ASSEMBLY_GUIDE_V4.pdf"
W, H = letter
ACCENT = colors.HexColor("#E86A17")
DARK = colors.HexColor("#1E242B")
MUTED = colors.HexColor("#5B6570")
LIGHT = colors.HexColor("#F4F6F8")
WARN = colors.HexColor("#C0392B")

c = canvas.Canvas(str(OUT), pagesize=letter)

def header_bar(page_num, title):
    c.setFillColor(DARK); c.rect(0, H-46, W, 46, fill=1, stroke=0)
    c.setFillColor(ACCENT); c.rect(0, H-50, W, 4, fill=1, stroke=0)
    c.setFillColor(colors.white); c.setFont("Helvetica-Bold", 14)
    c.drawString(36, H-30, f"QUAD WIRE STRIPPER V4  |  {title}")
    c.setFont("Helvetica", 10); c.drawRightString(W-36, H-30, f"Page {page_num} / 5")

def step_badge(x, y, num, title):
    c.setFillColor(DARK); c.roundRect(x, y-4, 28, 28, 5, fill=1, stroke=0)
    c.setFillColor(colors.white); c.setFont("Helvetica-Bold", 14)
    c.drawCentredString(x+14, y+5, str(num))
    c.setFillColor(DARK); c.setFont("Helvetica-Bold", 13)
    c.drawString(x+38, y+5, title)

# ---------------- PAGE 1: COVER (IKEA STYLE) ----------------
c.setFillColor(DARK); c.rect(0, H-130, W, 130, fill=1, stroke=0)
c.setFillColor(ACCENT); c.rect(0, H-138, W, 8, fill=1, stroke=0)
c.setFillColor(colors.white); c.setFont("Helvetica-Bold", 28)
c.drawString(42, H-68, "QUAD WIRE STRIPPER V4")
c.setFont("Helvetica", 13); c.setFillColor(colors.HexColor("#CFD8DC"))
c.drawString(42, H-94, "4-Lane Automatic Wire Cutter & Dual-End Stripper (26-16 AWG)")
c.setFont("Helvetica-Bold", 10); c.setFillColor(ACCENT)
c.drawString(42, H-116, "ASSEMBLY & BRING-UP GUIDE  |  BAMBU P2S PLA  |  19/19 ENGINEERING CHECKS PASS")

# Main hero render
asm_png = str(ROOT / "CAD" / "Assembly_V4.png")
c.drawImage(asm_png, 50, 295, width=W-100, height=340, preserveAspectRatio=True, anchor="c")

# Info boxes (Time, Tools, Safety Warning)
c.setFillColor(LIGHT); c.roundRect(42, 180, 250, 95, 6, fill=1, stroke=0)
c.setFillColor(DARK); c.setFont("Helvetica-Bold", 11); c.drawString(54, 256, "BUILD TIME & TOOLS")
c.setFont("Helvetica", 9.5); c.setFillColor(MUTED)
for i, t in enumerate(["Print time: ~9 h (3 P2S PLA plates, 0 supports)", "Mechanical + wiring assembly: ~2.5 h", "Tools: M2/M3/M4 hex keys, soldering iron (225 C),", "multimeter, pliers, wire strippers, calipers"]):
    c.drawString(54, 238 - i*14, t)

c.setFillColor(colors.HexColor("#FDEDEC")); c.setStrokeColor(WARN); c.setLineWidth(1.5)
c.roundRect(308, 180, W-350, 95, 6, fill=1, stroke=1)
c.setFillColor(WARN); c.setFont("Helvetica-Bold", 11); c.drawString(320, 256, "CRITICAL SAFETY WARNING")
c.setFont("Helvetica", 9.5); c.setFillColor(DARK)
for i, t in enumerate(["1. SHARP BLADES: Do NOT fit blades until Step 7!", "2. Always unplug the 12 V battery before reaching in.", "3. V4 blade_guard + NC V-153-1C25 interlock MUST", "   be wired in series with E-stop on GPIO 4."]):
    c.drawString(320, 238 - i*14, t)

# Footer
c.setFillColor(LIGHT); c.roundRect(42, 60, W-84, 100, 6, fill=1, stroke=0)
c.setFillColor(DARK); c.setFont("Helvetica-Bold", 11); c.drawString(54, 140, "V4 UPGRADES SUMMARY")
c.setFont("Helvetica", 9.5); c.setFillColor(MUTED)
for i, t in enumerate(["- Hardened steel MK8 gears + 1.2x9x25 mm springs + shorter heavy-AWG bites -> 1.97x-2.92x grip margin",
                       "- Thickened jaw spine (14 mm) -> 2.42x stiffness @ 4-5 walls PLA (no solid infill required!)",
                       "- 15 mm blade cam with 3x 624ZZ bearings/jaw -> Hertz stress dropped 68.7 -> 56.1 MPa",
                       "- Exact nominal heat-set insert holes (M3 = 4.20 mm, M2 = 3.20 mm); Buy BOM total: $53.07"]):
    c.drawString(54, 122 - i*14, t)
c.showPage()

# ---------------- PAGE 2: PARTS OVERVIEW & EXPLODED VIEW ----------------
header_bar(2, "PARTS OVERVIEW & HARDWARE BADGES")
exp_png = str(ROOT / "CAD" / "Assembly_Exploded_V4.png")
c.drawImage(exp_png, 40, 390, width=W-80, height=330, preserveAspectRatio=True, anchor="c")

c.setFillColor(DARK); c.setFont("Helvetica-Bold", 12); c.drawString(42, 370, "PRINTED PARTS (20 STLs / 24 PIECES, PLA BASIC, 0 SUPPORTS)")
printed = [("base","x1"),("frame_up","x1"),("frame_down","x1"),("jaw_left","x1"),("jaw_right","x1"),("blade_cam","x1"),("blade_guard","x1"),("motor_plate","x2"),("pinch_arm","x2"),("lift_cam","x2"),("clamp_bar","x2"),("shuttle","x1"),("lid_nose","x1"),("lid_rear","x1"),("tie_spacer","x1"),("slug_tray","x1"),("selector_bracket","x1"),("link_dock","x1"),("coupon","x1"),("link_coupon","x1")]
for idx, (nm, q) in enumerate(printed):
    col, row = idx % 4, idx // 4
    x, y = 42 + col*134, 344 - row*24
    c.setFillColor(LIGHT); c.roundRect(x, y, 128, 19, 3, fill=1, stroke=0)
    c.setFillColor(ACCENT); c.roundRect(x+100, y+2, 25, 15, 3, fill=1, stroke=0)
    c.setFillColor(colors.white); c.setFont("Helvetica-Bold", 8.5); c.drawCentredString(x+112.5, y+6, q)
    c.setFillColor(DARK); c.setFont("Helvetica", 8.5); c.drawString(x+5, y+6, nm)

c.setFillColor(DARK); c.setFont("Helvetica-Bold", 12); c.drawString(42, 200, "KEY HARDWARE & ELECTRONICS (BUY TOTAL $53.07 + OWNED TRACKER)")
hw = [("BUY: 18 mm Snap-Off Blades (4 seg)","$5.45"), ("BUY: 624ZZ Bearings (8 used / 10pk)","$9.99"), ("BUY: Hardened Steel MK8 Gear (x2)","$13.62"),
      ("BUY: 1.2x9x25 mm Springs (3 used)","$9.02"), ("BUY: MODDIY USB-C Bulkhead (x1)","$14.99"), ("HAVE: NEMA 17 (x2), MG996R (x1), MS18 (x3)","Owned"),
      ("HAVE: ESP32, A4988 (x2), LM2596 (x2)","Owned"), ("HAVE: V-153-1C25 Interlock, 1000uF (x2)","Owned"), ("HAVE: 6x30 Pins (x2), M2/M3/M4 Hardware","Owned")]
for idx, (nm, pr) in enumerate(hw):
    col, row = idx % 2, idx // 2
    x, y = 42 + col*270, 174 - row*24
    c.setFillColor(LIGHT); c.roundRect(x, y, 260, 19, 3, fill=1, stroke=0)
    c.setFillColor(DARK); c.setFont("Helvetica", 8.5); c.drawString(x+6, y+6, nm)
    c.setFillColor(ACCENT if pr.startswith("$") else MUTED); c.setFont("Helvetica-Bold", 8.5); c.drawRightString(x+254, y+6, pr)
c.showPage()

# ---------------- PAGE 3: MECHANICAL ASSEMBLY STEPS 1-5 ----------------
header_bar(3, "MECHANICAL ASSEMBLY (STEPS 1-5)")
steps1 = [
    (1, "Print Coupon & Install Heat-Set Inserts",
     ["Print P_coupon_V4 first in PLA Basic; tune XY hole compensation in Bambu Studio until 6 mm dowel pin slides smoothly.",
      "Press 12x M3x6x4.2 inserts (frame_down, frame_up, jaw clamp pockets) and 13x M2x4x3.2 inserts (motor plates, shuttle, selector) at 225 C."]),
    (2, "Assemble Feed & Pull-Back Modules (x2)",
     ["Bolt each NEMA 17 to motor_plate with 4x M3x8 screws. Fit hardened steel MK8 drive gear on shaft (set screw on flat, groove aligned with wire lane).",
      "Mount 624ZZ idler bearing on pinch_arm with M4x14 screw + M4 nut. Pivot pinch_arm on motor_plate with M4x25 screw + double M4 locknuts.",
      "Mount MS18 servo + lift_cam on motor_plate (2x M2x6). Seat 1.2x9x25 mm compression spring between pinch_arm boss and motor_plate pocket."]),
    (3, "Assemble 15 mm Blade Cam & Thickened Jaws (NO BLADES YET!)",
     ["Stack 3x 624ZZ follower bearings inside each jaw pocket and secure with M4x25 axle bolt + M4 nut (3 bearings = 15 mm width).",
      "Bolt MG996R disc horn to blade_cam using 4x M2x12 screws from recessed side + M2 nuts. Mount MG996R to frame_down with 4x M3x8 screws.",
      "Place 1.2x9x25 mm return spring between jaw_left and jaw_right pockets; capture jaws between frame_up and frame_down on 2x 6x30 mm dowel pins."]),
    (4, "Mount Frames, Shuttle & Selector to Base",
     ["Bolt frame_up, frame_down, tie_spacer (M4x35), both motor_plates, and selector_bracket to base using 10x M3x12 screws + trapped M3 nuts.",
      "Slide shuttle onto base dovetail rails; connect MS18 selector horn crank pin (M2x8). Fit lid_nose, lid_rear, drag screws (4x M2x8), and slug_tray."]),
    (5, "Mount V-153-1C25 Interlock Switch & Removable Blade Guard",
     ["Fasten V-153-1C25 micro limit switch to frame_down right face (2x M3x8 into M3x6x4.2 inserts). Wire NC terminals in series with NC E-stop.",
      "Slide blade_guard over frame_up/frame_down and fasten with 2x M3x8 screws. Confirm audible click of V-153-1C25 lever when guard seats."]),
]
yy = H - 90
for num, title, bullets in steps1:
    step_badge(42, yy, num, title)
    yy -= 18
    c.setFont("Helvetica", 9.5); c.setFillColor(MUTED)
    for b in bullets:
        c.drawString(80, yy, "- " + b); yy -= 14
    yy -= 16

# Add FEA verification thumbnail at bottom of Page 3
fea_png = str(ROOT / "analysis" / "plots" / "fea_v4.png")
c.setFillColor(DARK); c.setFont("Helvetica-Bold", 10); c.drawString(42, 232, "STRUCTURAL VERIFICATION: 2-MESH CONVERGED JAW FEA (16 AWG CUT, MAX VM = 10.48 MPa vs 31 MPa Z-LIMIT)")
c.drawImage(fea_png, 42, 46, width=W-84, height=180, preserveAspectRatio=True, anchor="c")
c.showPage()

# ---------------- PAGE 4: PHOTO-BASED WIRING DIAGRAM ----------------
header_bar(4, "ELECTRONICS & PHOTO-BASED WIRING (STRICT CHECK PASS)")
wire_png = str(ROOT / "docs" / "wiring_to_mcu_V4.png")
c.drawImage(wire_png, 26, 60, width=W-52, height=H-125, preserveAspectRatio=True, anchor="c")
c.setFont("Helvetica", 8.5); c.setFillColor(MUTED)
c.drawString(36, 36, "Note: Wire V-153-1C25 blade-guard interlock (NC) in series with STOP button (NC) on GPIO 4. Fit 1000 uF 25 V bulk caps on 12 V & 6 V rails.")
c.showPage()

# ---------------- PAGE 5: BRING-UP, BLADE FIT & CALIBRATION ----------------
header_bar(5, "BRING-UP, BLADE INSTALLATION & CALIBRATION (STEPS 6-8)")
steps2 = [
    (6, "Pre-Power Voltage & Current Calibration (Motors/Servos Unplugged)",
     ["Confirm 5 A ATO blade fuse in inline holder and 1000 uF caps polarity. Connect 12 V battery; verify TP1 = 11.5-12.6 V.",
      "Trim LM2596 #1 to 6.00 V (TP3, MG996R rail) and LM2596 #2 to 5.20 V (TP4, MS18 rail).",
      "Trim both A4988 Vref pots (TP5) to 0.56 V (0.70 A/coil on R100) so NEMA 17 motor plates stay <= 37.5 C (PLA limit 50 C)."]),
    (7, "Flash V4 Firmware & Verify Safety Interlock (Still NO Blades!)",
     ["Flash firmware/quad_wire_stripper/quad_wire_stripper.ino (ESP32 DevKit V1, core 4.x, 115200 baud).",
      "Remove blade_guard -> send jaw 40 -> confirm machine stays stopped (STOP_NORMALLY_CLOSED = true).",
      "Re-seat blade_guard -> test jaw 0 / 90 / 174, pinch 0 / 1, lane 1..4, feed 50. Flip UP_REVERSE/DN_REVERSE if wire moves backward."]),
    (8, "Fit Carbon-Steel Blades & Calibrate on Scrap Wire",
     ["UNPLUG 12 V BATTERY. Snap 4 segments of 18 mm x 0.5 mm blade, seat into jaw pockets, and tighten clamp_bar with 6x M3x8 screws.",
      "Re-seat blade_guard, reconnect battery, and run awg 22 / strip 10 / length 100 / run on scrap PVC wire.",
      "Inspect bare copper for nicks; adjust JAW_US0 (+/-10 us) and FEED_TRIM if measured length differs from 100 mm. Test 16 AWG (3 mm bites)."]),
]
yy = H - 90
for num, title, bullets in steps2:
    step_badge(42, yy, num, title)
    yy -= 18
    c.setFont("Helvetica", 9.5); c.setFillColor(MUTED)
    for b in bullets:
        c.drawString(80, yy, "- " + b); yy -= 14
    yy -= 18

c.setFillColor(LIGHT); c.roundRect(42, 60, W-84, 150, 6, fill=1, stroke=0)
c.setFillColor(DARK); c.setFont("Helvetica-Bold", 11); c.drawString(54, 190, "V4 SERIAL CONSOLE QUICK REFERENCE (115200 BAUD)")
c.setFont("Courier", 9.5); c.setFillColor(DARK)
cmds = ["awg 26|24|22|20|18|16   Set wire gauge (V4 bites: 10,8,6,5,4,3 mm)",
        "strip 10..20            Strip length per end (mm)",
        "length 54..2000         Cut length (mm); min = 34 + 2*strip",
        "count 1..500            Batch quantity (auto thermal cooldown >45s on)",
        "lane 1..4 / loaded      Select wire lane / mark fresh wire at nose",
        "run / off / status      Start batch / disable all / print job state"]
for i, cmd in enumerate(cmds):
    c.drawString(54, 168 - i*16, cmd)
c.showPage()
c.save()
print("Generated", OUT)
