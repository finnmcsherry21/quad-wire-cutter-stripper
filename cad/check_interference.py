"""Exact-boolean interference check: static pose, then every motion the machine makes."""
import json, os, sys, itertools, numpy as np, trimesh, manifold3d as m3
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import model as M
from generate_cad import POSE, B, ROOT
man = json.load(open(B+"/manifest.json")); LOG = []
def say(*a): print(*a); LOG.append(" ".join(map(str, a)))
def mf(f):
    m = trimesh.load(f); m.merge_vertices(); return m3.Manifold(m3.Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32)))
S = {v["name"]: (v, mf(f"{B}/{v['file']}")) for v in man["vis"]}
bad = [n for n, (v, m) in S.items() if m.is_empty() and v["kind"] != "spring"]; say("bodies", len(S), "not manifold:", bad or "none")
G = {}
for n, (v, m) in S.items(): G.setdefault(v["group"], []).append(n)
def allowed(a, b):
    A, C = S[a][0], S[b][0]; k = {A["kind"], C["kind"]}
    if "spring" in k: return True                     # springs are drawn at one length
    if "screw" in k:                                  # threads engage inserts, nuts, motors and servo horns
        n = {A["base"], C["base"]}                    # 0.2 mm sacrificial bridging layers pierced on assembly; horn screw threads into the servo spline
        return n in ({"base", "M3x12"}, {"jaw_right", "M4x20"}, {"pinch_arm_up", "M4x14"}, {"pinch_arm_down", "M4x14"}, {"servo_blade_MG996R", "M3x8"})
    return {a, b} in ({"horn_blade", "servo_blade_MG996R"}, {"horn_selector", "servo_selector_MS18"})
def hits(p, pairs, lim=.05):
    out = []; T = {g: M.place(g, p) for g in G}; X = {}
    def body(n):
        if n not in X: X[n] = S[n][1].transform(T[S[n][0]["group"]][:3, :4])
        return X[n]
    for a, b in pairs:
        if allowed(a, b): continue
        A, C = body(a), body(b); ba, bb = A.bounding_box(), C.bounding_box()
        if any(ba[i] > bb[i+3] or bb[i] > ba[i+3] for i in range(3)): continue
        v = (A ^ C).volume()
        if v > lim: out.append((a, b, round(v, 2)))
    return out
allp = list(itertools.combinations(S, 2))
if __name__ == "__main__":
    fail = 0
    solid = [p for p in allp if "screw" not in (S[p[0]][0]["kind"], S[p[1]][0]["kind"])]
    h = hits(POSE, solid); fail += len(h); say("== static, feed pose, all non-fastener pairs: overlaps > 0.05 mm3:", h or "none")
    scr = [p for p in allp if "screw" in (S[p[0]][0]["kind"], S[p[1]][0]["kind"])]
    h = hits(POSE, scr); fail += len(h); say("== fasteners vs everything: overlaps > 0.05 mm3:", h or "none")
    cross = [p for p in allp if S[p[0]][0]["group"] != S[p[1]][0]["group"]]
    say("== motion sweeps (every pair of bodies in different moving groups, fasteners included)")
    acc = {}
    def run(lbl, poses):
        global fail; b = {}
        for p in poses:
            for x in hits({**POSE, **p}, cross): b[x[:2]] = max(b.get(x[:2], 0), x[2])
        fail += len(b); say(f"   {lbl}: {len(poses)} poses, overlaps:", b or "none")
    run("blade cam 0-166 deg (open, score, cut)", [dict(cam=float(a), s=M.cam_s(a)) for a in np.arange(0, 166.1, 2)])
    lift = lambda t: max(M.lift_phi(t), 0)
    run("both pinch arms closed (1 mm wire) to open", [dict(tU=float(t), tD=float(t), phU=lift(t), phD=lift(t)) for t in np.arange(0, 171, 5)])
    run("shuttle travel with pinch open", [dict(tU=165., phU=lift(165), dy=float(d)) for d in np.linspace(M.lane_dy(3), M.lane_dy(0), 25)])
    run("4 lanes x pinch on 1.0-3.0 mm wire x jaws open/strip/cut", [dict(dy=M.lane_dy(i), phU=M.arm_phi_for_wire(o), phD=M.arm_phi_for_wire(o), cam=float(c), s=M.cam_s(c)) for i in range(4) for o in (1., 2., 3.) for c in (0, 60, 160)])
    # wires
    def wire(od, x0, x1, y, z): return m3.Manifold(m3.Mesh(*(lambda t: (np.asarray(t.vertices, np.float32), np.asarray(t.faces, np.uint32)))(trimesh.creation.cylinder(od/2, segment=[[x0, y, z], [x1, y, z]], sections=48))))
    say("== wire path clearance"); wb = {}
    for sel in range(4):
        for od in (1.0, 2.03, 3.0):
            p = {**POSE, "dy": M.lane_dy(sel), "tU": 165., "phU": lift(165), "tD": 165., "phD": lift(165)}
            for i in range(4):
                y = M.LY[i]+p["dy"]; w = wire(od, -90, 45 if i == sel else -16.6, y, M.FLOOR+od/2+.05 if i != sel else max(M.FLOOR+od/2+.05, -2.05+od/2+.2))
                for n in S:
                    if S[n][0]["kind"] == "spring": continue
                    v = (S[n][1].transform(M.place(S[n][0]["group"], p)[:3, :4]) ^ w).volume()
                    if v > .05: wb[(n, sel, od, i == sel)] = round(v, 2)
    fail += len(wb); say("   4 lanes x 1.0 / 2.0 / 3.0 mm wire, pinches open, jaws open:", wb or "none")
    # idle wires while a thin wire is driven
    wb = {}
    for sel in range(4):
        for i in range(4):
            if i == sel: continue
            w = wire(3.0, -90, -16.6, M.LY[i]+M.lane_dy(sel), M.FLOOR+1.55)
            for n in G["armU"]+G["gearU"]+["motor_plate_up", "nema17_up"]:
                v = (S[n][1].transform(M.place(S[n][0]["group"], {**POSE, "dy": M.lane_dy(sel), "phU": 0})[:3, :4]) ^ w).volume()
                if v > .05: wb[(n, sel, i)] = round(v, 2)
    fail += len(wb); say("   3.0 mm idle wires beside a driven 1.0 mm wire:", wb or "none")
    say("RESULT", "PASS" if not fail else f"FAIL ({fail})")
    open(ROOT+"/analysis/interference_report.txt", "w").write("\n".join(LOG)+"\n")
