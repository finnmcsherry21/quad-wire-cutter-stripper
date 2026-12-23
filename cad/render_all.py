"""All product renders."""
import sys, numpy as np, trimesh, json
from render_lib import *
import model as M
from generate_cad import POSE
OUT = ROOT+"/renders/"; V = {v["name"]: v for v in MAN["vis"]}; ALL = list(V)
WC = [(.86, .13, .13), (.98, .80, .10), (.10, .42, .85), (.12, .60, .28)]; OD = [1.60, 1.78, 2.03, 2.34]; CD = [.76, .92, 1.20, 1.50]; CU = (.86, .50, .25)
INK = (20, 22, 26)
def cyl(name, d, a, b):
    f = f"{B}/w_{name}.stl"; trimesh.creation.cylinder(d/2, segment=[a, b], sections=40).export(f); return f
def base_pose(**k): return {**POSE, **k}
def scene(w, h, p, names, off={}, ss=2):
    s = Scene(w, h, ss=ss)
    for n in names:
        T = M.place(V[n]["group"], p).copy()
        if n in off: T = trans(off[n])@T
        s.add(V[n]["file"], COL[V[n]["kind"]], T)
    return s
def zc(i): return M.FLOOR+OD[i]/2+.05
def supply(s, p, tip, sel, x0=-105, idle=-22):
    for i in range(4):
        y = M.LY[i]+p["dy"]; s.add(cyl(f"s{i}", OD[i], (x0, y, zc(i)), (tip if i == sel else idle, y, zc(i))), WC[i], edges=False)
def piece(s, i, a, b, strip=(0, 0), y=0, tag="p"):
    z = zc(i); s.add(cyl(tag+"j", OD[i], (a+strip[0], y, z), (b-strip[1], y, z)), WC[i], edges=False)
    s.add(cyl(tag+"c", CD[i], (a, y, z), (b, y, z)), CU, edges=False)
def tagr(im, s, items, size=24):
    d = ImageDraw.Draw(im); f = font(size, True)
    for t, p3, xy, an in items: label(d, xy, s.px(p3) if p3 is not None else None, t, f, anchor=an)
    return d
def title(im, a, b, hd=0):
    if hd: o = Image.new("RGB", (im.width, im.height+hd), (255, 255, 255)); o.paste(im, (0, hd)); im = o
    d = ImageDraw.Draw(im); d.text((50, 40), a, font=font(44, True), fill=INK); d.text((50, 100), b, font=font(26), fill=(85, 90, 100)); return im
which = sys.argv[1:] or ["iso", "sel", "blade", "pull", "exp", "ortho", "plates"]
if "iso" in which:
    p = base_pose(); s = scene(2200, 1650, p, ALL); supply(s, p, 0, 2, x0=-125); piece(s, 2, 0, 112, (0, 12))
    s.camera((-3, -2, 22), (-.62, -1, .62), 178); im = s.shot(); title(im, "Quad wire cutter + stripper", "4 wires in, cut to length, both ends stripped. 26 to 16 AWG.")
    tagr(im, s, [("4 wires in", (-112, 6.9, 0), (80, 1010), "lm"), ("wire selector", (-38, -8, 5), (560, 1460), "lm"), ("cut + strip jaws", (-9, -22, -8), (1130, 1580), "lm"), ("one servo closes both jaws", (30, -28, 78), (1330, 190), "lm"),
                 ("pull-back feed motor", (35, -60, -8), (1560, 1530), "lm"), ("finished wire", (105, 0, 0), (1900, 1230), "lm")], 28); im.save(OUT+"assembly_iso.png")
if "sel" in which:
    p = base_pose(dy=M.lane_dy(1), tU=165., phU=M.lift_phi(165), cam=0, s=3.6)
    hide = {"frame_up", "motor_plate_up", "nema17_up", "servo_pinch_up_MS18", "tie_spacer", "jaw_left", "jaw_right"}
    keep = [n for n in ALL if V[n]["group"] in ("carr", "crank", "armU", "gearU") or n in ("base", "selector_bracket", "servo_selector_MS18")]
    keep += [n for n in ALL if n.startswith("M2x6") and V[n]["group"] == "frame" and M.place("frame", p)[0, 3] == 0 and poly(V[n]["file"]).GetBounds()[1] < -55]
    s = scene(2200, 1500, p, keep); supply(s, p, -12, 1, x0=-100); s.camera((-44, -2, 2), (-.75, -1, .85), 96); im = s.shot()
    tagr(im, s, [("shuttle, 4 grooves, 4.6 mm apart", (-21.5, -13.3, -1), (1330, 1330), "lm"), ("pinch arm lifts while it shifts", (-44, 3.2, 21), (1290, 180), "lm"), ("MS18 servo + crank", (-72, -14, -15.2), (60, 1330), "lm"), ("drag screw per wire", (-42.9, M.LY[0]+p["dy"], 12.5), (520, 330), "rm"),
                 ("selected wire", (-80, 0, 0), (60, 520), "lm"), ("brass feed wheel", (-31, -3.7, -4.5), (1600, 900), "lm")], 28); im = title(im, "Wire selector", "The orange shuttle slides sideways and lines one wire up with the single feed wheel. No funnel to jam. Frame hidden.", 150); im.save(OUT+"selector_closeup.png")
if "blade" in which:
    W, H = 2200, 1700; sheet = Image.new("RGB", (W, H), (255, 255, 255)); 
    st = next(a for a in np.arange(46, 160, .1) if M.cam_s(a) <= np.sqrt(2)*(CD[1]/2+.04)); p = base_pose(cam=float(st), s=M.cam_s(st))
    keep = [n for n in ALL if V[n]["group"] in ("jawL", "jawR", "camB")]+["spring_jaws"]
    keep += [n for n in ALL if n.startswith("pin6x30")]
    s = scene(1300, 1560, p, keep); piece(s, 1, -62, 34, (0, 10)); s.camera((0, 0, 30), (-1, -.75, .38), 128); im = s.shot(); sheet.paste(im, (0, 140)); 
    D = ImageDraw.Draw(sheet)
    for t, q3, xy in [("jaws rock on 6 mm steel pins", (-15, -8, 27.7), (690, 1040)), ("cam between the jaws, one MG996R", (-5, 0, 80), (420, 215)), ("clamp bar holds two blades", (-3, 15, 6), (60, 1530)), ("bearings ride the cam", (-5, 20, 73), (60, 330))]:
        a = s.px(q3); label(D, xy, (a[0], a[1]+140), t, font(26, True))
    for k, (nm, sub, c) in enumerate([("OPEN", "wire feeds through", 0.), ("STRIP", "V gap 1.41 mm on 20 AWG", float(st)), ("CUT", "edges cross, wire severed", 162.)]):
        q = base_pose(cam=c, s=M.cam_s(c)); keep = [n for n in ALL if n.startswith(("blade_L", "blade_R"))]
        s = scene(560, 430, q, keep); vz = (M.place("jawL", q)@[0, 0, M.ZJ, 1])[2]; w = vz if c > 1 else zc(1)
        if c < 160: s.add(cyl(f"ins{k}", OD[1], (-20, 0, w), (20, 0, w)), WC[1], edges=False); s.add(cyl(f"core{k}", CD[1], (-20.4, 0, w), (20, 0, w)), CU, edges=False)
        s.camera((0, 0, vz), (-1, 0, 0), 11); im = s.shot(ao=False); x, y = 1480, 170+k*505; sheet.paste(im, (x, y)); D.rectangle([x, y, x+560, y+430], outline=(120, 125, 135), width=3)
        D.text((x+4, y+436), nm, font=font(30, True), fill=INK); D.text((x+140, y+441), sub, font=font(25), fill=(85, 90, 100))
    title(sheet, "Cut and strip head", "Four snap-off blade segments make two facing V's. The gap changes by servo angle, so no blade swap between gauges.")
    sheet.save(OUT+"blade_head_closeup.png")
if "pull" in which:
    p = base_pose(cam=80., s=M.cam_s(80.), dy=M.lane_dy(1))
    keep = [n for n in ALL if V[n]["group"] in ("armD", "gearD", "liftD", "sprgD", "jawL", "jawR") or n in ("base", "motor_plate_down", "nema17_down", "servo_pinch_down_MS18", "slug_tray", "frame_down")]
    p.update(phD=M.arm_phi_for_wire(1.78))
    s = scene(2200, 1500, p, [n for n in keep if n != "frame_down"]); piece(s, 1, -10, 100, (10, 12)); s.add(cyl("slug", 1.78, (-9, -1, -16), (0, 2, -18)), WC[1], edges=False)
    s.camera((26, 0, 12), (.62, 1, .55), 122); im = s.shot()
    d = tagr(im, s, [("spring sets the pinch, MS18 lifts it", (54, -3, 44.2), (60, 180), "lm"), ("brass feed wheel on a NEMA 17", (31, 3.7, -11), (60, 1390), "lm"), ("blades score, wheel pulls", (9, 0, 0), (1660, 760), "lm"), ("scrap drops in the tray", (0, 30, -28), (1560, 1400), "lm")], 28); im = title(im, "Pull-back feed wheel", "After the cut, this wheel backs the wire into the blades and pulls it out again, so the second end is stripped too. Frame hidden.", 150); im.save(OUT+"pullback_closeup.png")
if "exp" in which:
    p = base_pose(); off = {}
    for n in ALL:
        g, k = V[n]["group"], V[n]["kind"]; b = poly(V[n]["file"]).GetBounds(); c = np.array([(b[0]+b[1])/2, (b[2]+b[3])/2, (b[4]+b[5])/2]); o = np.zeros(3)
        if n in ("base",) or (n.startswith(("M3x12", "nutM3"))): o += [0, 0, -45 if n == "base" else -45]
        elif n.startswith("slug"): o += [0, -95, -30]
        elif g == "jawL": o += [0, -58, 25]
        elif g == "jawR": o += [0, 58, 25]
        elif g == "camB": o += [10, 0, 62]
        elif n in ("servo_blade_MG996R",) or (n.startswith("M3x8") and c[0] > 17 and c[2] > 60): o += [75, 0, 62]
        elif n in ("frame_down",): o += [34, 0, 5]
        elif n in ("frame_up",): o += [-22, 0, 5]
        elif n.startswith(("tie", "spring_jaws")) : o += [0, 0, 5]
        elif n.startswith("pin6x30"): o += [0, np.sign(c[1])*26, 14]
        elif n.startswith(("M4x35",)): o += [58, 0, 5]
        elif g in ("carr",): o += [-62, 0, 0 if n == "shuttle" else 26 if k != "screw" else 44]
        elif n.startswith(("selector", "servo_sel", "horn_sel")) or g == "crank" or (k == "screw" and c[0] < -60 and abs(c[2]+21) < 3): o += [-100, 0, 0]
        elif g.endswith("U") or (c[0] < -18 and (n.endswith(("_up", "_up_MS18")) or k == "screw")):
            o += [-52, 60 if n in ("nema17_up", "servo_pinch_up_MS18") or (k == "screw" and c[1] > 17) else 22 if n.startswith("motor") else -10, 36 if False else 0]
        elif g.endswith("D") or c[0] > 17:
            o += [92, -60 if n in ("nema17_down", "servo_pinch_down_MS18") or (k == "screw" and c[1] < -17) else -22 if n.startswith("motor") else 10, 0]
        off[n] = o
    s = scene(2600, 1800, p, ALL, off); s.camera((2, 0, 30), (-.62, -1, .72), 300); im = s.shot(); title(im, "Exploded view", "16 different printed parts, two identical feed modules, one jaw pair."); im.save(OUT+"assembly_exploded.png")
if "ortho" in which:
    sheet = Image.new("RGB", (2400, 1900), (255, 255, 255)); D = ImageDraw.Draw(sheet); p = base_pose()
    bb = np.array([(np.array(poly(V[n]["file"]).GetBounds())) for n in ALL]); lo, hi = bb[:, ::2].min(0), bb[:, 1::2].max(0); print("ENVELOPE", lo.round(1), hi.round(1), (hi-lo).round(1))
    ct = (lo+hi)/2; sc = 190
    for (t, dr, up, xy) in (("Top", (0, 0, 1), (0, 1, 0), (40, 130)), ("Side (wire runs left to right)", (0, -1, 0), (0, 0, 1), (40, 1010)), ("Front (from the feed end)", (-1, 0, 0), (0, 0, 1), (1220, 1010))):
        s = scene(1140, 820, p, ALL); supply(s, p, 0, 2, x0=-100); piece(s, 2, 0, 80, (0, 12)); s.camera(ct, dr, sc if t != "Top" else sc, up); im = s.shot(); sheet.paste(im, xy); D.text((xy[0]+14, xy[1]+10), t, font=font(28, True), fill=INK)
        ax = {"Top": (0, 1), "Side (wire runs left to right)": (0, 2)}.get(t, (1, 2)); a, b = s.px(lo), s.px(hi); x0, x1 = sorted((a[0], b[0])); y0, y1 = sorted((a[1], b[1]))
        X, Y = xy; yy = Y+y1+28; D.line([X+x0, yy, X+x1, yy], fill=(60, 65, 75), width=3); D.text((X+(x0+x1)/2, yy+20), f"{hi[ax[0]]-lo[ax[0]]:.0f} mm", font=font(26, True), fill=INK, anchor="mm")
        xx = X+x0-(110 if t == "Top" else 26); D.line([xx, Y+y0, xx, Y+y1], fill=(60, 65, 75), width=3); D.text((xx-10, Y+(y0+y1)/2), f"{hi[ax[1]]-lo[ax[1]]:.0f} mm", font=font(26, True), fill=INK, anchor="rm")
    D.text((50, 40), "Overall size", font=font(44, True), fill=INK)
    d = [f"{(hi-lo)[0]:.0f} x {(hi-lo)[1]:.0f} x {(hi-lo)[2]:.0f} mm overall", "Base plate 117 x 62 mm", "4 wire lanes, 4.6 mm apart", "Up to 3.0 mm over the insulation", "Cut and strip gap set by one servo", "Motors drawn 40 mm long: measure yours"]
    for i, t in enumerate(d): D.text((1290, 230+i*62), t, font=font(32, i == 0), fill=INK)
    sheet.save(OUT+"assembly_ortho.png")
if "plates" in which:
    PL = json.load(open(B+"/plates.json")); S = 1000; sheet = Image.new("RGB", (2*S+200, S+470), (255, 255, 255)); D = ImageDraw.Draw(sheet)
    for i, (k, it) in enumerate(PL.items()):
        s = Scene(S, S); s.r.GradientBackgroundOff(); s.r.SetBackground(.95, .955, .965)
        for n in it: s.add(f"{B}/placed_{n}.stl", COL["accent"] if any(q in n for q in ("jaw", "cam_x", "shuttle", "pinch", "blade")) else (.42, .46, .52))
        s.camera((128, 128, 0), (0, 0, 1), 262, (0, 1, 0)); im = s.shot(); d = ImageDraw.Draw(im); a, b = s.px((0, 0, 0)), s.px((256, 256, 0)); d.rectangle([a[0], b[1], b[0], a[1]], outline=(60, 65, 75), width=3)
        for g, (nme, bb) in enumerate(it.items(), 1):
            m = trimesh.load(f"{B}/placed_{nme}.stl"); up = (m.face_normals[:, 2] > .98)&(m.area_faces > .05); c3 = m.triangles_center[up]; w = m.area_faces[up]; cc = m.bounds[:, :2].mean(0)
            if not len(c3): c3, w = m.triangles_center, m.area_faces
            q = c3[np.argmin(np.linalg.norm(c3[:, :2]-cc, axis=1)-np.minimum(w, 40)*.25)]; c = s.px(q); r = 17; d.ellipse([c[0]-r, c[1]-r, c[0]+r, c[1]+r], fill=(255, 255, 255), outline=INK, width=2); d.text(c, str(g), font=font(19, True), fill=INK, anchor="mm")
        ox = 60+i*(S+80); sheet.paste(im, (ox, 130)); D.text((ox, 60), f"Plate {i+1}: {k.split('_', 1)[1].replace('_', ' ')}", font=font(34, True), fill=INK, anchor="lm"); D.text((ox, 104), f"{len(it)} parts, Bambu P2S 256 x 256 mm, PLA, no supports", font=font(23), fill=(80, 85, 95), anchor="lm")
        for g, nme in enumerate(it, 1): D.text((ox+((g-1)//7)*400, 130+S+34+((g-1) % 7)*42), f"{g}  {nme.replace('_', ' ')}", font=font(24), fill=(30, 33, 38), anchor="lm")
    sheet.save(OUT+"plate_layout.png")
