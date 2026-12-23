"""Build every solid, export STEP (assembly + parts), print STLs and the render/check meshes."""
import json, os, sys, numpy as np, cadquery as cq
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import model as M
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..")); B = ROOT+"/build_cache"
for d in ("build_cache", "print/stl", "cad/parts"): os.makedirs(f"{ROOT}/{d}", exist_ok=True)
COL = dict(print=(.40, .43, .48), accent=(.98, .55, .08), servo=(.10, .10, .12), micro=(.12, .36, .82), motor=(.22, .23, .25), horn=(.93, .93, .90),
           steel=(.76, .78, .82), blade=(.62, .70, .78), brass=(.85, .67, .28), spring=(.55, .57, .62), screw=(.60, .62, .66))
POSE = dict(s=M.S_OPEN, cam=0.0, dy=M.lane_dy(2), phU=M.arm_phi_for_wire(2.03), phD=M.arm_phi_for_wire(2.03), tU=0.0, tD=0.0)
def tess(w, f, tol=.03, ang=.2): cq.exporters.export(w, f, tolerance=tol, angularTolerance=ang)
if __name__ == "__main__":
    vis, seen = [], {}; asm = cq.Assembly(name="quad_wire_stripper")
    for n, w, g, k in M.build():
        seen[n] = seen.get(n, 0)+1; nm = n if k != "screw" and seen[n] == 1 else f"{n}_{seen[n]:02d}"
        tess(w, f"{B}/{nm}.stl", *((.05, .35) if k in ("screw", "spring") else (.03, .2)))
        vis.append(dict(name=nm, base=n, file=nm+".stl", group=g, kind=k)); T = M.place(g, POSE)
        loc = cq.Location(cq.Plane(origin=tuple(T[:3, 3]), xDir=tuple(T[:3, 0]), normal=tuple(T[:3, 2])))
        asm.add(w, name=nm, loc=loc, color=cq.Color(*COL[k]))
    asm.export(ROOT+"/cad/quad_wire_stripper_assembly.step")
    Y = lambda w: w.rotate((0, 0, 0), (0, 1, 0), -90); Y2 = lambda w: w.rotate((0, 0, 0), (0, 1, 0), 90); I = lambda w: w
    X = lambda w: w.rotate((0, 0, 0), (1, 0, 0), 90); X2 = lambda w: w.rotate((0, 0, 0), (1, 0, 0), -90)
    PR = dict(base=(M.base(), I, 1), frame_down=(M.frame_down(), Y, 1), frame_up=(M.frame_up(), Y, 1), tie_spacer=(M.tie(), Y, 1), slug_tray=(M.tray(), I, 1),
              selector_bracket=(M.selector_bracket(), Y, 1), jaw_left=(M.arm(), Y, 1), jaw_right=(M.rz180(M.arm(True)), Y2, 1), clamp_bar=(M.clamp_bar(), Y, 2),
              blade_cam=(M.blade_cam(), Y, 1), motor_plate=(M.motor_plate(), X, 2), pinch_arm=(M.pinch_arm(), X, 2), lift_cam=(M.lift_cam(), X2, 2),
              shuttle=(M.shuttle(), I, 1), lid_nose=(M.lid_nose(), I, 1), lid_rear=(M.lid_rear(), I, 1), coupon=(M.coupon(), I, 1))
    parts = []
    for n, (w, f, q) in PR.items():
        w = f(w); b = w.val().BoundingBox(); w = w.translate((-b.xmin, -b.ymin, -b.zmin))
        assert len(w.solids().vals()) == 1 and w.val().isValid(), n
        if n not in ("base", "coupon"): w = M.bed_chamfer(w, "<Z", .4)
        cq.exporters.export(w, f"{ROOT}/cad/parts/{n}.step"); tess(w, f"{ROOT}/print/stl/{n}.stl", .02, .15)
        b = w.val().BoundingBox(); parts.append(dict(name=n, qty=q, vol=w.val().Volume()/1000, dim=[round(v, 1) for v in (b.xlen, b.ylen, b.zlen)]))
        print(f"{n:18s} x{q} {parts[-1]['vol']:6.1f} cm3 {parts[-1]['dim']}")
    json.dump(dict(vis=vis, parts=parts, pose=POSE, col=COL), open(B+"/manifest.json", "w"), indent=1)
    print(len(vis), "bodies")
