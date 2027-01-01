"""Build Quad Wire Stripper V4 CAD: Parts STEPs, grouped Assembly STEP, P2S PLA 3MFs, and renders."""
import json, math, os, pathlib, sys, zipfile
from xml.etree import ElementTree as ET
import numpy as np, cadquery as cq, trimesh
from shapely.ops import unary_union
from shapely import contains_xy, polygons
from scipy.signal import fftconvolve
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "cad"))
import model_v4 as M

CAD_DIR = ROOT / "CAD"
PARTS_DIR = CAD_DIR / "Parts"
STL_DIR = ROOT / "print" / "stl_v4"
PARTS_DIR.mkdir(parents=True, exist_ok=True)
STL_DIR.mkdir(parents=True, exist_ok=True)

# 1. Export all V4 printed parts in print orientation (STEP + STL)
I = lambda w: w
Y = lambda w: w.rotate((0, 0, 0), (0, 1, 0), -90)
Y2 = lambda w: w.rotate((0, 0, 0), (0, 1, 0), 90)
X = lambda w: w.rotate((0, 0, 0), (1, 0, 0), 90)
X2 = lambda w: w.rotate((0, 0, 0), (1, 0, 0), -90)

PR = {
    "base": (M.base(), I, 1),
    "frame_down": (M.frame_down(), Y, 1),
    "frame_up": (M.frame_up(), Y, 1),
    "tie_spacer": (M.tie(), Y, 1),
    "slug_tray": (M.tray(), I, 1),
    "selector_bracket": (M.selector_bracket(), Y, 1),
    "jaw_left": (M.arm(), Y, 1),
    "jaw_right": (M.rz180(M.arm(True)), Y2, 1),
    "clamp_bar": (M.clamp_bar(), Y, 2),
    "blade_cam": (M.blade_cam(), Y, 1),
    "blade_guard": (M.blade_guard(), I, 1),
    "motor_plate": (M.motor_plate(), X, 2),
    "pinch_arm": (M.pinch_arm(), X, 2),
    "lift_cam": (M.lift_cam(), X2, 2),
    "shuttle": (M.shuttle(), I, 1),
    "lid_nose": (M.lid_nose(), I, 1),
    "lid_rear": (M.lid_rear(), I, 1),
    "coupon": (M.coupon(), I, 1),
    "link_dock": (M.link_dock(), I, 1),
    "link_coupon": (M.link_coupon(), I, 1),
}

print("Exporting V4 printed parts...")
part_info = {}
for name, (solid, rot_fn, qty) in PR.items():
    w = rot_fn(solid)
    bb = w.val().BoundingBox()
    w = w.translate((-bb.xmin, -bb.ymin, -bb.zmin))
    step_p = PARTS_DIR / f"P_{name}_V4.step"
    stl_p = STL_DIR / f"{name}.stl"
    cq.exporters.export(w, str(step_p))
    cq.exporters.export(w, str(stl_p), tolerance=0.04, angularTolerance=0.25)
    bb2 = w.val().BoundingBox()
    part_info[name] = dict(qty=qty, size_mm=[round(bb2.xmax, 1), round(bb2.ymax, 1), round(bb2.zmax, 1)], vol_cm3=round(w.val().Volume()/1000.0, 2))
print(f"Exported {len(PR)} V4 STEP & STL parts.")

# 2. Build grouped, colour-coded Assembly STEP (V4)
POSE = dict(s=M.S_OPEN, cam=0.0, dy=M.lane_dy(2), phU=M.arm_phi_for_wire(2.03), phD=M.arm_phi_for_wire(2.03), tU=0.0, tD=0.0)
COL = {
    "print": (0.36, 0.40, 0.46), "accent": (0.95, 0.48, 0.08), "servo": (0.12, 0.12, 0.14),
    "micro": (0.12, 0.38, 0.85), "motor": (0.20, 0.22, 0.25), "horn": (0.93, 0.93, 0.90),
    "steel": (0.76, 0.78, 0.82), "blade": (0.62, 0.72, 0.80), "brass": (0.35, 0.37, 0.40),
    "spring": (0.55, 0.58, 0.63), "screw": (0.58, 0.60, 0.64),
}

def group_name(n, k):
    if n.startswith("pin6x30"): return "Group_Pins"
    if n.startswith(("brg_", "idler_")): return "Group_Bearings"
    if k == "screw": return "Group_Bolts_Nuts_Washers"
    if k == "spring": return "Group_Springs"
    if k in ("servo", "micro", "motor", "horn"): return "Group_Motors_Servos"
    if k in ("blade", "brass"): return "Group_Blades_Gears"
    if n in ("jaw_left", "jaw_right", "blade_cam", "lift_cam_up", "lift_cam_down", "pinch_arm_up", "pinch_arm_down", "shuttle", "clamp_bar_L", "clamp_bar_R"): return "Group_Printed_Moving"
    return "Group_Printed_Structure"

asm = cq.Assembly(name="QuadWireStripper_V4")
sub = {}
render_items = []
seen = {}
for n, w, g, k in M.build():
    seen[n] = seen.get(n, 0) + 1
    nm = n if k != "screw" and seen[n] == 1 else f"{n}_{seen[n]:02d}"
    T = M.place(g, POSE)
    loc = cq.Location(cq.Plane(origin=tuple(T[:3, 3]), xDir=tuple(T[:3, 0]), normal=tuple(T[:3, 2])))
    gn = group_name(n, k)
    if gn not in sub:
        sub[gn] = cq.Assembly(name=gn)
    sub[gn].add(w, name=nm, loc=loc, color=cq.Color(*COL[k]))
    if k != "screw":
        render_items.append((nm, w.val().located(loc), COL[k], gn))

# Add link dock beside machine
dock = M.link_dock()
db = dock.val().BoundingBox()
DY = -72.0 - db.ymax
dock_loc = cq.Location(cq.Vector(0, DY, -35))
sub["Group_Printed_Structure"].add(dock, name="link_dock", loc=dock_loc, color=cq.Color(*COL["print"]))
render_items.append(("link_dock", dock.val().located(dock_loc), COL["print"], "Group_Printed_Structure"))

for gn, sa in sorted(sub.items()):
    asm.add(sa, name=gn)
asm.export(str(CAD_DIR / "QuadWireStripper_Assembly_V4.step"))
print("Exported CAD/QuadWireStripper_Assembly_V4.step")

# 3. Pack Bambu P2S 256x256 mm PLA 3MF plates
BED, EDGE, GAP = 256, 6, 5
PLATES = {
    "QuadWireStripper_Plate01_P2S_PLA_0.4_V4": ["base", "frame_down", "frame_up", "motor_plate", "selector_bracket", "slug_tray", "coupon"],
    "QuadWireStripper_Plate02_P2S_PLA_0.4_V4": ["jaw_left", "jaw_right", "blade_cam", "blade_guard", "shuttle", "pinch_arm", "lift_cam", "clamp_bar", "lid_nose", "lid_rear", "tie_spacer"],
    "QuadWireStripper_Plate03_P2S_PLA_0.4_V4": ["link_dock", "link_coupon"],
}

def make_mask(m, pad):
    t = m.triangles[:, :, :2]
    ar = np.abs(np.cross(np.c_[t[:, 1]-t[:, 0], np.zeros(len(t))], np.c_[t[:, 2]-t[:, 0], np.zeros(len(t))])[:, 2])
    poly = unary_union(polygons(t[ar > 1e-6])).buffer(pad)
    x0, y0, x1, y1 = poly.bounds
    gx = np.arange(np.floor(x0), np.ceil(x1)+1)
    gy = np.arange(np.floor(y0), np.ceil(y1)+1)
    X, Y = np.meshgrid(gx, gy, indexing="ij")
    return contains_xy(poly.buffer(0.7), X, Y), np.array([gx[0], gy[0]])

def write_3mf(out_path, placed_meshes):
    ns = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
    ET.register_namespace("", ns)
    model = ET.Element(f"{{{ns}}}model", unit="millimeter")
    res = ET.SubElement(model, f"{{{ns}}}resources")
    build = ET.SubElement(model, f"{{{ns}}}build")
    for idx, (nm, m) in enumerate(placed_meshes, 1):
        obj = ET.SubElement(res, f"{{{ns}}}object", id=str(idx), type="model", name=nm)
        mesh_el = ET.SubElement(obj, f"{{{ns}}}mesh")
        verts = ET.SubElement(mesh_el, f"{{{ns}}}vertices")
        for v in m.vertices:
            ET.SubElement(verts, f"{{{ns}}}vertex", x=f"{v[0]:.4f}", y=f"{v[1]:.4f}", z=f"{v[2]:.4f}")
        tris = ET.SubElement(mesh_el, f"{{{ns}}}triangles")
        for f in m.faces:
            ET.SubElement(tris, f"{{{ns}}}triangle", v1=str(int(f[0])), v2=str(int(f[1])), v3=str(int(f[2])))
        ET.SubElement(build, f"{{{ns}}}item", objectid=str(idx))
    xml_bytes = ET.tostring(model, encoding="utf-8", xml_declaration=True)
    ct = b"""<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>"""
    rels = b"""<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2015/02/3dmodel"/></Relationships>"""
    with zipfile.ZipFile(out_path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", ct)
        z.writestr("_rels/.rels", rels)
        z.writestr("3D/3dmodel.model", xml_bytes)

plate_summary = {}
for pname, names in PLATES.items():
    occ = np.zeros((BED+1, BED+1))
    border = np.ones_like(occ); border[EDGE:BED+1-EDGE, EDGE:BED+1-EDGE] = 0
    items = []
    for n in names:
        q = PR[n][2]
        for i in range(q):
            m = trimesh.load(str(STL_DIR / f"{n}.stl"))
            m.merge_vertices()
            items.append((n if i == 0 else f"{n}_{i+1}", m))
    items.sort(key=lambda it: -np.prod(it[1].extents[:2]))
    placed = []
    for nm, m in items:
        best = None
        for rot in (0, 90):
            q = m.copy()
            q.apply_transform(trimesh.transformations.rotation_matrix(np.radians(rot), (0, 0, 1)))
            q.apply_translation([-q.bounds[0][0], -q.bounds[0][1], -q.bounds[0][2]])
            big, o = make_mask(q, GAP)
            small, o2 = make_mask(q, 0)
            c1 = fftconvolve(occ, big[::-1, ::-1].astype(float), "full")
            c2 = fftconvolve(border, small[::-1, ::-1].astype(float), "full")
            nx_max = BED - EDGE - int(math.ceil(q.extents[0]))
            ny_max = BED - EDGE - int(math.ceil(q.extents[1]))
            for tx in range(EDGE, max(EDGE, nx_max+1), 2):
                for ty in range(EDGE, max(EDGE, ny_max+1), 2):
                    score = tx + ty * 1.001 + 0.2 * max(tx, ty)
                    if best and score >= best[0]: continue
                    ix, iy = tx + int(o[0]) + big.shape[0] - 1, ty + int(o[1]) + big.shape[1] - 1
                    ix2, iy2 = tx + int(o2[0]) + small.shape[0] - 1, ty + int(o2[1]) + small.shape[1] - 1
                    if ix < c1.shape[0] and iy < c1.shape[1] and ix2 < c2.shape[0] and iy2 < c2.shape[1]:
                        if c1[ix, iy] < 0.5 and c2[ix2, iy2] < 0.5:
                            best = (score, tx, ty, q, small, o2)
        if not best: raise RuntimeError(f"Could not place {nm} on {pname}")
        _, tx, ty, q, small, o2 = best
        q.apply_translation([tx, ty, 0])
        sx, sy = tx + int(o2[0]), ty + int(o2[1])
        occ[max(0,sx):min(BED+1,sx+small.shape[0]), max(0,sy):min(BED+1,sy+small.shape[1])] = np.maximum(
            occ[max(0,sx):min(BED+1,sx+small.shape[0]), max(0,sy):min(BED+1,sy+small.shape[1])],
            small[max(0,-sx):small.shape[0]-max(0,sx+small.shape[0]-BED-1), max(0,-sy):small.shape[1]-max(0,sy+small.shape[1]-BED-1)]
        )
        placed.append((nm, q))
    out_3mf = CAD_DIR / f"{pname}.3mf"
    write_3mf(out_3mf, placed)
    bmin = np.min([m.bounds[0] for _, m in placed], axis=0)
    bmax = np.max([m.bounds[1] for _, m in placed], axis=0)
    plate_summary[pname] = dict(count=len(placed), bounds_mm=[round(float(x),1) for x in bmax], fits_256=bool(bmax[0]<=256 and bmax[1]<=256))
    print(f"Packed {pname}.3mf: {len(placed)} parts, max=({bmax[0]:.1f}, {bmax[1]:.1f}, {bmax[2]:.1f}) mm")

# 4. Render crisp Assembly_V4.png and Assembly_Exploded_V4.png
def render_scene(out_png, title, explode=False):
    fig = plt.figure(figsize=(10, 7.5), dpi=160)
    ax = fig.add_subplot(111, projection="3d")
    ax.set_facecolor("#f7f8fa")
    fig.patch.set_facecolor("#f7f8fa")
    all_pts = []
    exp_map = {"Group_Printed_Moving": (0, 0, 28), "Group_Motors_Servos": (0, -32, 0), "Group_Bearings": (0, 0, 38), "Group_Blades_Gears": (0, 18, 12), "Group_Springs": (0, 0, 45), "Group_Pins": (25, 0, 20)}
    for nm, shape, col, gn in render_items:
        verts, tris = shape.tessellate(0.6)
        if not tris: continue
        V = np.array([[v.x, v.y, v.z] for v in verts])
        if explode:
            off = np.array(exp_map.get(gn, (0, 0, 0)), dtype=float)
            if nm == "blade_guard": off = np.array([0, 42, 10], dtype=float)
            elif nm == "link_dock": off = np.array([0, -45, 0], dtype=float)
            elif nm == "base": off = np.array([0, 0, -25], dtype=float)
            V = V + off
        all_pts.append(V)
        F = V[np.array(tris)]
        # Simple Lambertian directional shading for crisp CAD look
        nrm = np.cross(F[:, 1] - F[:, 0], F[:, 2] - F[:, 0])
        nl = np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-9
        nrm = nrm / nl
        ld = np.array([0.45, -0.55, 0.70]); ld /= np.linalg.norm(ld)
        shade = 0.42 + 0.58 * np.clip(nrm @ ld, 0, 1)
        fc = np.clip(np.array(col)[None, :] * shade[:, None], 0, 1)
        poly = Poly3DCollection(F, facecolors=fc, edgecolors="none", linewidths=0)
        ax.add_collection3d(poly)
    P = np.vstack(all_pts)
    mid = (P.max(0) + P.min(0)) / 2.0
    rad = (P.max(0) - P.min(0)).max() * 0.52
    ax.set_xlim(mid[0]-rad, mid[0]+rad)
    ax.set_ylim(mid[1]-rad, mid[1]+rad)
    ax.set_zlim(mid[2]-rad, mid[2]+rad)
    ax.view_init(elev=24, azim=-42)
    ax.set_axis_off()
    ax.set_title(title, fontsize=13, fontweight="bold", pad=8)
    plt.tight_layout()
    plt.savefig(out_png, dpi=160, bbox_inches="tight")
    plt.close()

render_scene(CAD_DIR / "Assembly_V4.png", "Quad Wire Stripper V4 — Assembled (with Blade Guard, 15 mm 3x624ZZ Cam & Link Dock)", explode=False)
render_scene(CAD_DIR / "Assembly_Exploded_V4.png", "Quad Wire Stripper V4 — Exploded View", explode=True)
print("Rendered CAD/Assembly_V4.png and CAD/Assembly_Exploded_V4.png")

(CAD_DIR / "build_V4.json").write_text(json.dumps(dict(version="V4", parts=part_info, plates=plate_summary), indent=2))
print("BUILD_V4 DONE")
