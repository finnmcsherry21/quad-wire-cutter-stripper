"""Quad wire cutter / dual-end stripper V4: parametric CadQuery model. Units mm.
V4 upgrades: 3x624ZZ (15mm) cam, thickened jaw spine, optimized cam law (174 deg), TAIL=24.5/SPR_C1=5.0/lift_h=12.6, 4.20/3.20 nominal insert holes, removable blade_guard + V-153-1C25 safety interlock.

World: +X = wire travel (downstream), Z up, blade plane x = 0, selected wire on y = 0, z ~ 0.
Every solid is modelled in its world REFERENCE pose; place(group, pose) returns the motion.
Reference pose: jaws just closed (s = 0), carriage centred, pinch arms resting on a 1 mm wire.
"""
import cadquery as cq, numpy as np
from math import sin, cos, tan, radians, degrees, sqrt, pi, asin

# ----------------------------------------------------------------- main parameters
LANES = 4; PITCH = 4.6; GROOVE = 3.4; FLOOR = -1.9      # wire lanes in the shuttle
D_UP, D_DN = 34.0, 30.0                                 # blade plane -> feed nips
GEAR_R, HOB_R, GEAR_L, HOB_END = 5.5, 5.0, 11.0, 3.7    # MK8 5 mm bore, 11 x 11 mm
Z_G = FLOOR-0.2-GEAR_R                                  # feed shaft height (-7.6)
FACE = 20.0                                             # motor face -> gear groove
BR = 6.5                                                # 624 bearing OD/2 (4x13x5)
Z_B0, Z_B1 = -35.0, -29.5                               # base plate bottom / top
# jaws
HP, VP, VB, ZJ = 8.0, 28.0, 40.0, -0.3                   # pivot y, blade->pivot, pivot->follower, z trim
S_OPEN, S_CUT = 3.6, -0.35                              # half distance between V roots
R_OPEN = 20.0                                           # blade cam pitch radius when open
XW = 11.15; XF0, XF1 = 11.3, 15.7                       # arm half width, frame plate inner/outer x
SEG, BW, BT = 12.5, 18.0, 0.5                           # one 18 mm snap-off segment
CAM_Z = VP+VB+ZJ
# pinch arms (local xr = distance outward from the blades along X, measured from the feed shaft)
PX, PZ, TAIL = 14.0, 20.5, 24.5
Z_IDL = Z_G+HOB_R+0.95+BR                               # idler axle on a 1 mm wire
OPEN_UP = 3.4; LC_X, LC_Z = 2.7, PZ+TAIL
SPR_L, SPR_K, SPR_C1 = 25.0, 4.19, 5.0                  # spring free length, N/mm, squeeze on 1 mm wire
# selector
CR, ZC = 8.0, -21.0
FIT = dict(pin_snug=6.05, pin_run=6.3, m3_ins=4.20, m2_ins=3.20, m2=2.4, m3=3.4, m4=4.3, slide=0.3, blade=0.1)

# ----------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1): return cq.Workplane("XY").box(x1-x0, y1-y0, z1-z0, centered=False).translate((x0, y0, z0))
def cx(r, x0, x1, y, z): return cq.Workplane("YZ").center(y, z).circle(r).extrude(x1-x0).translate((x0, 0, 0))
def cy(r, y0, y1, x, z): return cq.Workplane("XZ").center(x, z).circle(r).extrude(-(y1-y0)).translate((0, y0, 0))
def cz(r, z0, z1, x, y): return cq.Workplane("XY").center(x, y).circle(r).extrude(z1-z0).translate((0, 0, z0))
def px(pts, x0, x1): return cq.Workplane("YZ").polyline([tuple(map(float, p)) for p in pts]).close().extrude(x1-x0).translate((x0, 0, 0))
def py(pts, y0, y1): return cq.Workplane("XZ").polyline([tuple(map(float, p)) for p in pts]).close().extrude(-(y1-y0)).translate((0, y0, 0))
def cone_x(r0, r1, x0, x1, y=0, z=0):
    return cq.Workplane(obj=cq.Solid.makeCone(r0, r1, x1-x0, cq.Vector(x0, y, z), cq.Vector(1, 0, 0)))
def hexa(af, h, o, d, flat=0):
    pl = cq.Plane(origin=o, normal=d); return cq.Workplane(pl).transformed(rotate=(0, 0, flat)).polygon(6, af/cos(pi/6)).extrude(h)
def rz180(w): return w.rotate((0, 0, 0), (0, 0, 1), 180)
def U(*a):
    r = a[0]
    for b in a[1:]: r = r.union(b)
    return r
def bed_chamfer(w, sel, d=0.5):
    s = w.val(); s = s.Solids()[0] if hasattr(s, "Solids") else s
    E = [e for f in w.faces(sel).vals() for e in f.outerWire().Edges()]
    for dd in (d, .8*d, .6*d):
        for keep in (0, 1.5, 4):
            try:
                o = s.chamfer(dd, None, [e for e in E if e.Length() > keep])
                if o.isValid() and len(o.Solids()) == 1 and o.Volume() > .97*s.Volume(): return cq.Workplane(obj=o.Solids()[0])
            except Exception: pass
    print("   bed chamfer skipped", sel); return w

# ----------------------------------------------------------------- blades and jaws
q = sqrt(.5)
def blade_pts(up, c=0.0):
    """Left jaw, (y, z). Obtuse 120 deg corner at the V root, edge at 45 deg."""
    e = np.array([q, q]); n = np.array([cos(radians(165)), sin(radians(165))]); L = BW/sin(radians(60))
    r = np.zeros(2); P = [r, e*SEG, e*SEG+n*L, n*L]
    if c:   # pocket: grow the three non-cutting sides
        sp = np.array([-q, q]); P = [r-e*c, e*(SEG+c), e*(SEG+c)+n*L+sp*c, n*L+sp*c-e*c]
    P = [(p[0], p[1] if up else -p[1]) for p in P]; return [(a, b+ZJ) for a, b in P]
def blade(up): return px(blade_pts(up), -.05-BT, -.05)
FY = -(R_OPEN+(S_OPEN-0)*VB/VP)          # follower y at s = 0 (first order, refined by kin)
CLAMP = [(-15.2, 0.0), (-16.2, 14.5), (-16.2, -14.5)]
def arm(right=False):
    z = lambda P: [(a, b+ZJ) for a, b in P]
    nose = px(z([(-2.55, 0), (6.3, 8.85), (6.3, 10.3), (3, 12), (-2.5, 12.6), (-2.5, 18.5), (-23.5, 18.5), (-23.5, -15), (-20, -18.5), (-5, -18.5), (3, -12), (6.3, -10.3), (6.3, -8.85)]), -XW, -.05)
    f = FY; link = px(z([(-2.5, 13.2), (-2.5, 24), (-1.4, 27), (-1.4, 30), (-2.4, 34), (-24.5, 56.5), (f+2, 58), (f+2, VP+VB+11), (f-13.5, VP+VB+11), (f-14.5, VP+VB+10), (f-14.5, 60), (-20.5, 33), (-19.0, 25), (-18.5, 13.2)]), -XW, XW)
    link = link.cut(box(-.05, 12, -30, -10.3, 10, 18.8+ZJ)).cut(box(-.05, 12, -11, 0, 10, 14.2+ZJ))   # room for blade + clamp bar
    a = nose.union(link)
    a = a.cut(cx(FIT["pin_run"]/2, -XW-1, XW+1, -HP, VP+ZJ))
    zb = VP+VB+ZJ
    a = a.cut(box(-7.65, 7.65, f-7.3, f+5, zb-7.3, zb+7.3)).cut(cx(FIT["m4"]/2, -XW-1, XW+1, f, zb))
    a = a.cut(hexa(7.3, 5, ((-XW-1.5) if right else (XW-3.5), f, zb), (1, 0, 0)))
    if right: a = a.union(cx(3, -XW+3.5, -XW+3.7, f, zb))            # 0.2 mm sacrificial layer over the nut pocket
    for up in (1, 0): a = a.cut(px(blade_pts(up, FIT["blade"]), -.05-BT-.05, 1))
    for y, zz in CLAMP: a = a.cut(cx(FIT["m3_ins"]/2, -7.2, 1, y, zz+ZJ))
    zs = 19.2+ZJ; hole = cy(5.2, -7.5, 0, 0, zs); k = 5.2*q
    a = a.cut(hole).cut(cq.Workplane("XZ").polyline([(k, zs-k), (6.0, zs-1.3), (6.0, zs+1.3), (k, zs+k)]).close().extrude(-7.5).translate((0, -7.5, 0)))
    return a
def clamp_bar():
    b = px([(-19.6, -18+ZJ), (-10.8, -18+ZJ), (-10.8, 18+ZJ), (-19.6, 18+ZJ)], -.05, 2.95)
    for y, zz in CLAMP: b = b.cut(cx(FIT["m3"]/2, -1, 5, y, zz+ZJ))
    return b

def jaw_ang(s): return -2*asin(s/(2*VP)) if s >= 0 else 2*asin(-s/(2*VP))
def follower(s):
    a = jaw_ang(s); y, z = FY+HP, VB; return (-HP+y*cos(a)-z*sin(a), VP+ZJ+y*sin(a)+z*cos(a))
# cam law: servo angle (deg) -> half gap s (mm)
LAW = [(0, 3.6), (3, 3.6), (30, 1.35), (42, 1.18), (110, 0.44), (166, -0.25), (174, -0.35)]
def cam_s(a):
    from scipy.interpolate import PchipInterpolator as P
    x, y = zip(*LAW); return float(P(x, y)(np.clip(a, x[0], x[-1])))
def cam_pts():
    from shapely.geometry import Point, Polygon
    from shapely.ops import unary_union
    A = np.arange(0, 174.01, .5); C = []
    for a in A:
        y, z = follower(cam_s(a)); z -= CAM_Z; t = radians(-a)
        for sg in (1, -1):
            yy = sg*y; C.append(Point(yy*cos(t)-(z if sg > 0 else z)*sin(t), yy*sin(t)+z*cos(t)).buffer(BR, 96))
    p = Point(0, 0).buffer(FY*-1-1, 256).difference(unary_union(C).buffer(.02))
    p = max(p.geoms, key=lambda g: g.area) if p.geom_type != "Polygon" else p
    p = p.buffer(-.6).buffer(.6)          # drop the thin beak behind the drop-off
    return [c for c in p.simplify(.012).exterior.coords][:-1]
def blade_cam():
    c = px(cam_pts(), -7.5, 7.5).cut(cx(10.3, 5.7, 8.5, 0, 0)).cut(cx(3.2, -8.5, 8.5, 0, 0))
    for i in range(4):
        yy, zz = 7.5*cos(i*pi/2), 7.5*sin(i*pi/2)
        c = c.cut(cx(1.2, -8.5, 8.5, yy, zz)).cut(cx(2.3, -8.5, -3.5, yy, zz))
    return c.translate((0, 0, CAM_Z))

# ----------------------------------------------------------------- frame plates
FOOT_B = [-7.5, 18.0]
def foot_trap(w, x, y, dirx=True, t=6.4):
    """M3 screw from below + nut slid in sideways."""
    w = w.cut(cz(1.7, -32, -18.5, x, y))
    return w.cut(box(x-t/2-1, x+t/2+1, y-2.9, y+2.9, -25.6, -22.9) if dirx else box(x-2.9, x+2.9, y-2.95, y+20, -25.6, -22.9))
def frame_down():
    o = [(-12.4, -31), (24, -31), (24, 30), (20.5, 50), (20.5, 81), (-40.5, 81), (-40.5, 60), (-15.2, 53.2), (-15.2, 15), (-12.4, 13)]
    p = px(o, XF0, XF1)
    for y in (-34.92, 14.58): p = p.union(px([(y-5.5, 57.5+ZJ), (y+5.5, 57.5+ZJ), (y+5.5, 78.5+ZJ), (y-5.5, 78.5+ZJ)], XF1-.01, 20.7))
    p = p.cut(box(0, 30, -31.0, 10.7, CAM_Z-10.2, CAM_Z+10.2))
    for y in (-34.92, 14.58):
        for z in (-5, 5): p = p.cut(cx(FIT["m3_ins"]/2, 0, 30, y, CAM_Z+z))
    p = p.union(cx(4.0, XF1-.01, 20, 0, 0)).cut(cx(2.1, 0, 30, 0, 0)).cut(cone_x(4.8, 2.0, XF0-.01, XF0+2.8)).cut(cone_x(2.05, 2.7, 19.2, 20.01))
    for y in (-HP, HP): p = p.cut(cx(FIT["pin_snug"]/2, XF0-1, XF0+4.5, y, VP+ZJ)).cut(cx(2, 0, 30, y, VP+ZJ))
    p = p.cut(cx(FIT["m4"]/2, 0, 30, 0, 42))
    # V4: M3x6x4.2 insert for removable blade guard + V-153-1C25 safety interlock switch mount (2x M3 at 22.2 mm spacing)
    p = p.cut(cx(FIT["m3_ins"]/2, XF1-4.0, XF1+1, 20.0, 26.0))
    p = p.cut(cx(FIT["m3_ins"]/2, XF1-4.0, XF1+1, 18.0, 4.0)).cut(cx(FIT["m3_ins"]/2, XF1-4.0, XF1+1, 18.0, -18.2))
    p = p.cut(px([(14.5, -14), (20.5, -10), (20.5, 12), (14.5, 16)], 0, 30))
    for y in FOOT_B: p = foot_trap(p, (XF0+XF1)/2, y)
    return p
def frame_up():
    o = [(-12.4, -31), (24, -31), (24, 30), (13, 48), (-13, 48), (-15.2, 40), (-15.2, 15), (-12.4, 13)]
    p = px(o, XF0, XF1)
    p = p.cut(cx(1.95, 0, 30, 0, 0)).cut(cone_x(4.4, 1.9, XF0-.01, XF0+2.5)).cut(cone_x(1.9, 2.75, XF1-1.0, XF1+.01))
    for y in (-HP, HP): p = p.cut(cx(FIT["pin_snug"]/2, XF0-1, XF0+4.5, y, VP+ZJ)).cut(cx(2, 0, 30, y, VP+ZJ))
    p = p.cut(cx(FIT["m4"]/2, 0, 30, 0, 42)).cut(cx(FIT["m3_ins"]/2, XF1-4.0, XF1+1, 20.0, 26.0)).cut(px([(14.5, -14), (20.5, -10), (20.5, 12), (14.5, 16)], 0, 30))
    for y in FOOT_B: p = foot_trap(p, (XF0+XF1)/2, y)
    return rz180(p)
def tie(): return cx(4, -11.25, 11.25, 0, 42).cut(cx(FIT["m4"]/2, -20, 20, 0, 42))

# ----------------------------------------------------------------- feed module (local: xr, motor at -y); used twice
FOOT_M = [-9.0, 9.0]; YN = -15.9
def motor_plate():
    y0, y1 = -FACE, -FACE+4
    p = py([(-19.4, -31), (20, -31), (20, 14), (41.5, 34), (41.5, 56), (-10, 56), (-10, 22), (-19.4, 14)], y0, y1)
    p = p.union(box(-13.4, 20, y1-.01, -13, -31, -20))
    p = p.union(cy(5.5, y1-.01, -9.4, PX, PZ)).union(py([(34.4, 37), (41.5, 37), (41.5, 55), (34.4, 55)], y1-.01, -.6))
    p = p.cut(cy(11.2, y0-1, y1+1, 0, Z_G)).cut(box(-30, 30, -18.2, 0, -7, 6).intersect(box(-30, 29, -18.2, y1+.01, -7, 6)))
    for a in (-15.5, 15.5):
        for b in (-15.5, 15.5): p = p.cut(cy(1.7, y0-1, y1+1, a, Z_G+b)).cut(cy(3.2, y1, -5, a, Z_G+b))
    p = p.cut(cy(FIT["m4"]/2, y0-1, 0, PX, PZ))
    p = p.cut(cq.Workplane("YZ").center(-6.2, LC_Z).circle(5.2).extrude(2.05).translate((34.4, 0, 0)))
    c = LC_X+5.35; p = p.cut(box(c-11.5, c+11.5, y0-1, y1+1, LC_Z-6.15, LC_Z+6.15))
    for s in (-1, 1): p = p.cut(cy(FIT["m2_ins"]/2, y0-1, y1+1, c+s*13.75, LC_Z))
    for x in FOOT_M:
        p = p.cut(cz(1.7, -32, -18.5, x, YN)).cut(box(x-2.9, x+2.9, YN-3.35, -10, -25.6, -22.9))
    return p
NR = 90      # nut turned so that a flat faces the idle wires
def pinch_arm():
    y0, y1 = -9.2, -3.2; w = 4.0
    a = U(cy(4.6, y0, y1, 0, Z_IDL), py([(-4.2, Z_IDL), (4.2, Z_IDL), (4.2, 13), (9, 16.4), (PX, 16.2), (PX+4, 21), (PX+4, PZ+TAIL+3.5), (PX-4, PZ+TAIL+3.5), (PX-4, 29), (7, 25.5), (0, 24.5), (-4.2, 20)], y0, y1), cy(5.5, y0, y1, PX, PZ))
    a = a.cut(box(-9, 9, y0-1, y1+1, -9, Z_IDL-3.5)).union(cy(3.0, y1-.01, y1+.5, 0, Z_IDL).cut(box(-9, 9, -9, 0, -9, Z_IDL-3.5)))
    a = a.union(cq.Workplane("YZ").center(-6.2, LC_Z).circle(3.0).extrude(3.0).translate((PX+4, 0, 0)))
    a = a.cut(cy(2.1, y0-1, y1+2, 0, Z_IDL)).cut(cy(FIT["m4"]/2, y0-1, y1+1, PX, PZ))
    a = a.cut(hexa(7.3, 4.3, (0, y0-1, Z_IDL), (0, 1, 0), NR))
    return a.union(cy(2.6, y0+3.3, y0+3.5, 0, Z_IDL))
def lift_h(t, h0=7.0, h1=12.6, T=150.0): return h0+(h1-h0)*np.clip(t, 0, T)/T
def lift_pts():
    """Flat-follower cam: support function h(t) -> envelope p = h n + h' t."""
    P = []; T = 150.
    for d in np.arange(0, 360, 2.0):
        if d <= T: h, hp = lift_h(d), (12.6-7)/radians(T)
        elif d <= T+25: h, hp = 12.6, 0
        else:
            u = (d-T-25)/(360-T-25); h = 12.6-(5.6)*(u*u*(3-2*u)); hp = -5.6*6*u*(1-u)/radians(360-T-25)
        t = radians(d); P.append((h*cos(t)-hp*sin(t), h*sin(t)+hp*cos(t)))
    from shapely.geometry import MultiPoint
    return list(MultiPoint(P).convex_hull.exterior.coords)[:-1]
def lift_cam():
    """Reference: t = 0 faces the tail (+xr) -> pinch closed. Rotating by -t lifts."""
    c = py(lift_pts(), -9.0, -3.4); L = radians(150+12)
    s = box(-3.6, 11.0, -9.1, -7.3, -2.9, 2.9).rotate((0, 0, 0), (0, 1, 0), -degrees(L))
    c = c.cut(s).cut(cy(3.7, -9.1, -7.3, 0, 0)).cut(cy(2.6, -10, 0, 0, 0)); return c.translate((LC_X, 0, LC_Z))

# ----------------------------------------------------------------- wire shuttle
LY = [(i-(LANES-1)/2)*PITCH for i in range(LANES)]
XN0, XN1, XR0, XR1 = -26.8, -16.2, -54.5, -41.2
def shuttle():
    yz = [(-5.5, -15.2), (5.5, -15.2), (5.5, -9.2), (9.6, -5.1), (9.6, 2), (-15.6, 2), (-15.6, -5.1)]
    nose = px(yz, XN0, XN1).intersect(py([(XN0, -16), (-21.5, -16), (-21.5, -10.4), (XN1, -5.1), (XN1, 3), (XN0, 3)], -30, 30))
    rear = px(yz, XR0, XR1).intersect(py([(XR1, -16), (-48, -16), (-48, -11.6), (XR0, -5.1), (XR0, 3), (XR1, 3)], -30, 30))
    foot = py([(-49.5, -29.3), (-20, -29.3), (-20, -28.3), (-21.5, -26.8), (-21.5, -14.5), (-48, -14.5), (-48, -26.8), (-49.5, -28.3)], -5.5, 5.5)
    s = U(foot, nose, rear)
    for y in LY:
        g = lambda a, b, w: cx(w/2, a, b, y, FLOOR+w/2).union(box(a, b, y-w/2, y+w/2, FLOOR+w/2, 3))
        s = s.cut(g(-60, -10, GROOVE))
        for x, d in ((XN1, -1), (XN0, 1), (XR0, 1), (XR1, -1)):
            s = s.cut(cone_x(2.2, 1.7, x-.01, x+.8, y, FLOOR+1.7) if d > 0 else cone_x(1.7, 2.2, x-.8, x+.01, y, FLOOR+1.7))
    for x, y in LID_N+LID_R: s = s.cut(cz(FIT["m2_ins"]/2, -3.2, 3, x, y))
    return s.cut(box(-49, -43.5, -1.35, 1.35, -19.2, -10.8))
LID_N = [(-19.8, -12.6)]; LID_R = [(-51, -12.6), (-44.8, -12.6)]
DRAG = [(-42.9, LY[0]), (-44.9, LY[1]), (-42.9, LY[2]), (-44.9, LY[3])]
def lid_nose():
    l = box(-23.4, XN1, -15.6, 9.6, 2.05, 4.65)
    for x, y in LID_N: l = l.cut(cz(1.2, 0, 9, x, y))
    return l
def lid_rear():
    l = box(XR0, XR1, -15.6, 9.6, 2.05, 4.65).union(box(-46.6, XR1, -9.4, 8.7, 4.6, 6.1))
    for x, y in LID_R: l = l.cut(cz(1.2, 0, 9, x, y))
    for x, y in DRAG: l = l.cut(cz(FIT["m2_ins"]/2, 0, 9, x, y))
    return l
XS = -51.0           # selector horn front face
def selector_bracket():
    x0 = XS-12.6; x1 = x0+5.2
    b = px([(-28, -31), (22, -31), (22, 8), (-22, 8), (-28, 2)], x0, x1)
    b = b.cut(box(x0-1, x1+1, -5.35-11.5, -5.35+11.5, ZC-6.15, ZC+6.15))
    for s in (-1, 1): b = b.cut(cx(FIT["m2_ins"]/2, x0-1, x1+1, -5.35+s*13.75, ZC))
    b = b.cut(box(x0-1, x1+1, -17, 17, -3.6, 3.4))
    for y in FOOT_S: b = foot_trap(b, x0+2.6, y)
    return b
FOOT_S = [-24.0, 16.0]

# ----------------------------------------------------------------- base and tray
def base():
    b = box(-66, 51, -31, 31, Z_B0, Z_B1).edges("|Z").fillet(5)
    r = lambda P: py(P, -19, 12.4)
    b = b.union(r([(-19.7, -29.6), (-19.7, -28.15), (-21.2, -26.65), (-21.2, -25.5), (-16.4, -25.5), (-16.4, -29.6)]))
    b = b.union(r([(-49.8, -29.6), (-49.8, -28.15), (-48.3, -26.65), (-48.3, -25.5), (-53.3, -25.5), (-53.3, -29.6)]))
    c = .15; g = lambda x0, x1, y0, y1: box(x0-c, x1+c, y0-c, y1+c, Z_B1-1.55, Z_B1+1)
    b = b.cut(g(XF0, XF1, -12.4, 24)).cut(g(-XF1, -XF0, -24, 12.4))
    b = b.cut(g(D_DN-19.4, D_DN+20, -20, -16)).cut(g(D_DN-13.4, D_DN+20, -16.2, -13)).cut(g(-D_UP-20, -D_UP+19.4, 16, 20)).cut(g(-D_UP-20, -D_UP+13.4, 13, 16.2))
    b = b.cut(g(XS-12.6, XS-7.4, -28, 22))
    for x, y in base_screws():
        b = b.cut(cz(1.7, Z_B0+3.2, Z_B1+1, x, y)).cut(cz(3.1, Z_B0-1, Z_B0+3.2, x, y)).union(cz(2.5, Z_B0+3.2, Z_B0+3.4, x, y))
    return b
def base_screws():
    m = (XF0+XF1)/2
    return ([(m, y) for y in FOOT_B]+[(-m, -y) for y in FOOT_B]+[(D_DN+x, YN) for x in FOOT_M]+[(-D_UP-x, -YN) for x in FOOT_M]+[(XS-10, y) for y in FOOT_S])
def tray():
    t = box(-8.3, 8.3, -34, 34, -29.4, -21.4).cut(box(-7.1, 7.1, -32.8, 32.8, -28.2, 0))
    return t.union(box(-5, 5, -40, -33.9, -29.4, -27.4))

def blade_guard():
    """V4 removable PLA safety guard over the exposed V-blades; depresses V-153-1C25 interlock switch lever when seated."""
    # U-shroud straddling outer faces of frame_up (-15.7) and frame_down (+15.7), clear of jaw_right full-open swing (y_max ~ 28.5)
    w = box(-18.7, 18.7, 30.0, 33.2, -12.0, 32.0)                    # front shield wall (+Y)
    w = w.union(box(-18.7, -15.9, 15.0, 33.2, 18.0, 32.0))           # left (-X) mounting ear
    w = w.union(box(15.9, 18.7, 15.0, 33.2, 18.0, 32.0))             # right (+X) mounting ear
    # Switch actuator tab reaching down to the V-153-1C25 roller lever outside the switch body (y=28.5..33.2)
    w = w.union(box(15.9, 21.5, 28.5, 33.2, -8.0, 20.0))
    # M3 mounting holes on left/right ears at y=20, z=26
    w = w.cut(cx(FIT["m3"]/2, -20, -14, 20.0, 26.0)).cut(cx(FIT["m3"]/2, 14, 20, 20.0, 26.0))
    # Finger-safe inspection slot (4 mm tall, cannot admit finger)
    w = w.cut(box(-8.0, 8.0, 29.0, 34.5, -2.0, 2.0))
    return w

def v153_switch():
    """Reference geometry for owned V-153-1C25 micro limit switch (28 x 16 x 10 mm body) mounted on frame_down."""
    return box(15.9, 25.9, 12.0, 28.0, -21.0, 7.0)

def coupon():
    """Blade pocket, pin bores 6.05 / 6.15 / 6.3, M3 insert 4.0 / 4.1 / 4.2, M2 insert 3.0 / 3.1, MS18 window."""
    c = box(0, 62, 0, 42, 0, 6)
    P = np.array(blade_pts(1, FIT["blade"]))-[0, ZJ]; P = P-P.min(0)+[3, 3]
    c = c.cut(cq.Workplane("XY").polyline([tuple(p) for p in P]).close().extrude(2).translate((0, 0, 5.4)))
    for i, d in enumerate((6.05, 6.15, 6.3)): c = c.cut(cz(d/2, -1, 9, 41+i*8.6, 9))
    for i, d in enumerate((4.1, 4.2, 4.3)): c = c.cut(cz(d/2, -1, 9, 39+i*8, 20))
    for i, d in enumerate((3.1, 3.2, 3.3)): c = c.cut(cz(d/2, -1, 9, 39+i*8, 29))
    c = c.cut(box(4, 27, 25.5, 37.8, -1, 9)).cut(cz(FIT["m4"]/2, -1, 9, 55, 29))
    for i in range(3): c = c.cut(box(36+i*4, 37.2+i*4, 36, 39, 5.4, 9))
    return c

# ----------------------------------------------------------------- bought / owned hardware (reference geometry)
def nema17():
    m = cq.Workplane("XY").rect(42.3, 42.3).extrude(-40).edges("|Z").chamfer(4)
    m = m.union(cz(11, 0, 2, 0, 0)).union(cz(2.5, 0, 24, 0, 0))
    for a in (-15.5, 15.5):
        for b in (-15.5, 15.5): m = m.cut(cz(1.5, -4.5, 1, a, b))
    return m
def mk8():
    g = cz(GEAR_R, 0, GEAR_L, 0, 0).cut(cz(2.5, -1, 20, 0, 0)); z = GEAR_L-HOB_END
    R = 1.7; c = GEAR_R-.55+R
    return g.cut(cq.Workplane("XZ").center(c, z).circle(R).revolve(360, (-c, -1), (-c, 1)))
def brg(): return cz(BR, 0, 5, 0, 0).cut(cz(2.0, -1, 6, 0, 0)).cut(cz(5.6, 4.7, 6, 0, 0).cut(cz(3.4, 4, 7, 0, 0)))
def mg996r():
    b = box(-10.17-20.35, -10.17+20.35, -9.85, 9.85, 0, 37).edges("|Z").fillet(1)
    f = box(-10.17-27, -10.17+27, -9.85, 9.85, 27, 29.5)
    for s in (-1, 1):
        for y in (-5, 5): f = f.cut(cz(2.2, 20, 40, -10.17+s*24.75, y))
    return U(b, f, cz(6.5, 37, 38.6, 0, 0), cz(2.95, 38.6, 42.4, 0, 0))
def mg_horn():
    h = cz(10, 42.5, 44.5, 0, 0).union(cz(4.6, 39.2, 42.5, 0, 0)).cut(cz(3, 39, 42.5, 0, 0)).cut(cz(1.6, 39, 46, 0, 0))
    for i in range(4): h = h.cut(cz(1.1, 40, 46, 7.5*cos(i*pi/2), 7.5*sin(i*pi/2)))
    return h
def ms18():
    b = box(-5.35-11.25, -5.35+11.25, -5.9, 5.9, 0, 22.7); f = box(-5.35-16.1, -5.35+16.1, -5.9, 5.9, 15.9, 18.4)
    for s in (-1, 1): f = f.cut(cz(1.1, 10, 20, -5.35+s*13.75, 0))
    return U(b, f, cz(5.9, 22.7, 26.5, 0, 0), cz(2.2, 26.5, 29.3, 0, 0))
def ms_horn(L=10.6):
    h = cz(3.4, 27.2, 31, 0, 0).union(box(0, L-2, -2.4, 2.4, 29.4, 31)).union(cz(2.4, 29.4, 31, L-2, 0))
    return h.cut(cz(2.25, 27, 29.4, 0, 0)).cut(cz(1.1, 26, 32, 0, 0)).cut(cz(1.05, 26, 32, 8, 0))
def spring(L, od=8.0, w=1.0, n=7):
    r = (od-w)/2; hx = cq.Wire.makeHelix((L-w)/n, L-w, r)
    return cq.Workplane("XZ", origin=(r, 0, 0)).circle(w/2).sweep(cq.Workplane(obj=hx), isFrenet=True).translate((0, 0, w/2))
HEAD = {2: (1.9, 2), 3: (2.75, 3), 4: (3.5, 4)}; NUT = {2: (4, 1.6), 3: (5.5, 2.4), 4: (7, 3.2)}
def screw(d, L):
    r, h = HEAD[d]; s = cz(d/2-.02, 0, L, 0, 0).union(cz(r, -h, 0, 0, 0)); return s.cut(hexa({2: 1.5, 3: 2.5, 4: 3}[d], h*.55, (0, 0, -h), (0, 0, 1)))
def nut(d): af, h = NUT[d]; return hexa(af, h, (0, 0, 0), (0, 0, 1)).cut(cz(d/2+.0, -1, 9, 0, 0))
def orient(w, o, d, roll=0):
    """Map local +Z to direction d, origin to o."""
    p = cq.Plane(origin=o, normal=d); w = w.rotate((0, 0, 0), (0, 0, 1), roll) if roll else w
    return cq.Workplane(obj=w.val().moved(p.location) if hasattr(w.val(), "moved") else w.val())

def feed(local, x):  # local feed module -> world
    return local.translate((D_DN, 0, 0)) if x == "D" else rz180(local).translate((-D_UP, 0, 0))

def build():
    """[(name, solid, group, kind)]"""
    P = []; add = lambda n, w, g, k: P.append((n, w, g, k))
    add("base", base(), "frame", "print"); add("frame_down", frame_down(), "frame", "print"); add("frame_up", frame_up(), "frame", "print")
    add("tie_spacer", tie(), "frame", "print"); add("slug_tray", tray(), "tray", "print"); add("selector_bracket", selector_bracket(), "frame", "print"); add("blade_guard", blade_guard(), "frame", "accent"); add("switch_interlock_V153", v153_switch(), "frame", "micro")
    add("jaw_left", arm(), "jawL", "accent"); add("jaw_right", rz180(arm(True)), "jawR", "accent")
    add("clamp_bar_L", clamp_bar(), "jawL", "print"); add("clamp_bar_R", rz180(clamp_bar()), "jawR", "print")
    for i, up in enumerate((1, 0)):
        add(f"blade_L{i+1}", blade(up), "jawL", "blade"); add(f"blade_R{i+1}", rz180(blade(up)), "jawR", "blade")
    add("blade_cam", blade_cam(), "camB", "accent")
    # MG996R: shaft along -X, mounted on the outside of the downstream plate
    mg = lambda w: w.rotate((0, 0, 0), (0, 1, 0), -90).rotate((0, 0, 0), (1, 0, 0), -90).translate((20.7+29.5, 0, CAM_Z))
    add("servo_blade_MG996R", mg(mg996r()), "frame", "servo"); add("horn_blade", mg(mg_horn()), "camB", "horn")
    for g, sg in (("jawL", 1), ("jawR", -1)):
        for i, x in enumerate((-7.5, -2.5, 2.5)): add(f"brg_{g}_{i+1}", orient(brg(), (x, sg*FY, CAM_Z), (1, 0, 0)), g, "steel")
        add(f"pin6x30_{g}", cx(3, -15, 15, -sg*HP, VP+ZJ), "frame", "steel")
    add("spring_jaws", orient(spring(15.0, od=9.0, w=1.2, n=9), (0, -7.5, 19.2+ZJ), (0, 1, 0)), "frame", "spring")
    for m in "UD":
        f = lambda w: feed(w, m); nm = {"U": "up", "D": "down"}[m]
        add(f"motor_plate_{nm}", f(motor_plate()), "frame", "print"); add(f"nema17_{nm}", f(orient(nema17(), (0, -FACE, Z_G), (0, 1, 0))), "frame", "motor")
        add(f"mk8_{nm}", f(orient(mk8(), (0, HOB_END-GEAR_L, Z_G), (0, 1, 0))), "gear"+m, "brass")
        add(f"pinch_arm_{nm}", f(pinch_arm()), "arm"+m, "accent"); add(f"idler_{nm}", f(orient(brg(), (0, -2.7, Z_IDL), (0, 1, 0))), "arm"+m, "steel")
        add(f"lift_cam_{nm}", f(lift_cam()), "lift"+m, "print")
        sv = lambda w: w.rotate((0, 0, 0), (0, 0, 1), 180).rotate((0, 0, 0), (1, 0, 0), -90).translate((LC_X, -FACE-18.4, LC_Z))
        add(f"servo_pinch_{nm}_MS18", f(sv(ms18())), "frame", "micro")
        hh = ms_horn().rotate((0, 0, 0), (1, 0, 0), -90).rotate((0, 0, 0), (0, 1, 0), -162).translate((LC_X, -FACE-18.4, LC_Z))
        add(f"horn_pinch_{nm}", f(hh), "lift"+m, "horn")
        add(f"spring_pinch_{nm}", f(orient(spring(SPR_L-SPR_C1, od=9.0, w=1.2, n=9), (PX+4, -6.2, LC_Z), (1, 0, 0)).translate((-.05, 0, 0))), "sprg"+m, "spring")
    add("shuttle", shuttle(), "carr", "accent"); add("lid_nose", lid_nose(), "carr", "print"); add("lid_rear", lid_rear(), "carr", "print")
    sel = lambda w: w.rotate((0, 0, 0), (0, 0, 1), 0).rotate((0, 0, 0), (0, 1, 0), 90)
    s = ms18().rotate((0, 0, 0), (0, 0, 1), 90).rotate((0, 0, 0), (0, 1, 0), 90).translate((XS-31, 0, ZC)); add("servo_selector_MS18", s, "frame", "micro")
    h = ms_horn().rotate((0, 0, 0), (0, 1, 0), 90).rotate((0, 0, 0), (1, 0, 0), 0).translate((XS-31, 0, ZC)); h = h.rotate((0, 0, ZC), (1, 0, ZC), 0)
    # horn arm points to -Z after the rotation above; turn it to +Z
    h = h.rotate((XS, 0, ZC), (XS+1, 0, ZC), 180); add("horn_selector", h, "crank", "horn")
    for (d, L, o, dr, g) in fasteners(): add(f"M{d}x{L}", orient(screw(d, L), o, dr), g, "screw")
    for (d, o, dr, g, roll) in nuts(): add(f"nutM{d}", orient(nut(d), o, dr, roll), g, "screw")
    return P

def fasteners():
    F = []; a = lambda d, L, o, dr, g: F.append((d, L, o, dr, g))
    for x, y in base_screws(): a(3, 12, (x, y, Z_B0+3.2), (0, 0, 1), "frame")
    for y, z in CLAMP: a(3, 8, (2.95, y, z+ZJ), (-1, 0, 0), "jawL"); a(3, 8, (-2.95, -y, z+ZJ), (1, 0, 0), "jawR")
    a(4, 25, (-XW, FY, CAM_Z), (1, 0, 0), "jawL"); a(4, 25, (-XW, -FY, CAM_Z), (1, 0, 0), "jawR")
    a(4, 35, (XF1, 0, 42), (-1, 0, 0), "frame")
    for y in (-34.92, 14.58):
        for z in (-5, 5): a(3, 8, (23.2, y, CAM_Z+z), (-1, 0, 0), "frame")
    for i in range(4): a(2, 12, (-3.5, 7.5*cos(i*pi/2), CAM_Z+7.5*sin(i*pi/2)), (1, 0, 0), "camB")
    a(3, 8, (5.7, 0, CAM_Z), (1, 0, 0), "camB"); a(3, 8, (18.7, 20.0, 26.0), (-1, 0, 0), "frame"); a(3, 8, (-18.7, 20.0, 26.0), (1, 0, 0), "frame")
    for m, sx, sy, x0 in (("U", -1, -1, -D_UP), ("D", 1, 1, D_DN)):
        w = lambda x, y, z: (x0+sx*x, sy*y, z)
        for p in (-15.5, 15.5):
            for r in (-15.5, 15.5): a(3, 8, w(p, -16, Z_G+r), (0, -sy, 0), "frame")
        a(4, 14, w(0, 2.3, Z_IDL), (0, -sy, 0), "arm"+m); a(4, 25, w(PX, -3.2, PZ), (0, -sy, 0), "frame")
        for s in (-1, 1): a(2, 6, w(LC_X+5.35+s*13.75, -22.5, LC_Z), (0, sy, 0), "frame")
    for x, y in LID_N+LID_R: a(2, 6, (x, y, 4.65), (0, 0, -1), "carr")
    for x, y in DRAG: a(2, 8, (x, y, 9.5), (0, 0, -1), "carr")
    for s in (-1, 1): a(2, 6, (XS-15.1, -5.35+s*13.75, ZC), (1, 0, 0), "frame")
    a(2, 8, (XS-1.6, 0, ZC+CR), (1, 0, 0), "crank")
    return F
def nuts():
    N = []; a = lambda d, o, dr, g, r=0: N.append((d, o, dr, g, r))
    for x, y in base_screws(): a(3, (x, y, -25.45), (0, 0, 1), "frame", 90 if abs(abs(y)-15.9) < .01 else 0)
    a(4, (XW-3.4, FY, CAM_Z), (1, 0, 0), "jawL"); a(4, (XW-3.4, -FY, CAM_Z), (1, 0, 0), "jawR")
    a(4, (-XF1, 0, 42), (-1, 0, 0), "frame")
    for i in range(4): a(2, (7.7, 7.5*cos(i*pi/2), CAM_Z+7.5*sin(i*pi/2)), (1, 0, 0), "camB")
    for m, sx, sy, x0 in (("U", -1, -1, -D_UP), ("D", 1, 1, D_DN)):
        w = lambda x, y, z: (x0+sx*x, sy*y, z)
        a(4, w(0, -9.15, Z_IDL), (0, sy, 0), "arm"+m, NR); a(4, w(PX, -23.25, PZ), (0, sy, 0), "frame"); a(4, w(PX, -26.5, PZ), (0, sy, 0), "frame")
    a(2, (XS, 0, ZC+CR), (1, 0, 0), "crank")
    return N

# ----------------------------------------------------------------- motion
def R4(axis, ang, o):
    c, s = cos(ang), sin(ang); R = {"x": [[1, 0, 0], [0, c, -s], [0, s, c]], "y": [[c, 0, s], [0, 1, 0], [-s, 0, c]]}[axis]
    T = np.eye(4); T[:3, :3] = R; o = np.array(o, float); T[:3, 3] = o-np.array(R)@o; return T
def arm_phi_for_wire(od):
    """pinch arm rotation (rad, + = open) resting on a wire of diameter od (1.0 mm = 0)."""
    return asin((od-1.0)*.95/PX)
_LP = None
def lift_phi(t):
    """arm rotation when the lift cam has turned t degrees (cam contact only)."""
    from scipy.optimize import brentq
    global _LP
    if _LP is None: _LP = np.array(lift_pts())
    H = lambda d: float((_LP@[cos(radians(d)), sin(radians(d))]).max())
    return brentq(lambda p: (PX-LC_X)*cos(p)+TAIL*sin(p)-4-H(t-degrees(p)), -.1, .5)
def place(g, p):
    """p: s, dy, phU, phD, tU, tD, cam"""
    if g == "jawL": return R4("x", jaw_ang(p["s"]), (0, -HP, VP+ZJ))
    if g == "jawR": return R4("x", -jaw_ang(p["s"]), (0, HP, VP+ZJ))
    if g == "camB": return R4("x", radians(p["cam"]), (0, 0, CAM_Z))
    if g == "carr": T = np.eye(4); T[1, 3] = p["dy"]; return T
    if g == "crank": return R4("x", -asin(np.clip(p["dy"]/CR, -1, 1)), (0, 0, ZC))
    for m, sg, x0 in (("U", -1, -D_UP), ("D", 1, D_DN)):
        if g == "arm"+m: return R4("y", sg*p["ph"+m], (x0+sg*PX, 0, PZ))
        if g == "lift"+m: return R4("y", sg*radians(p["t"+m]), (x0+sg*LC_X, 0, LC_Z))
    return np.eye(4)
def lane_dy(i): return -LY[i]

# ----------------------------------------------------------------- Mini Factory link dock (added Dec 28, 2026)
# Separate tray beside the machine: holds the owned 830-point breadboard (ESP32 + drivers) and a rear wall
# with a USB-C panel-mount bulkhead cutout. Nothing on the machine itself changes.
BB_L, BB_W, BB_T = 165.0, 55.0, 10.0        # 830-point breadboard (Arduino / Elecromaker list 165 x 55 x 10)
DOCK_WALL, DOCK_FLOOR, DOCK_REAR_T = 2.7, 3.0, 4.0
DOCK_POCKET_C = 0.4                         # clearance around the breadboard (Prusa 0.3+ moving/slide fit start)
USB_GAP = 28.0                              # breadboard end -> rear wall inner face: room for the USB-C plug + moulding
USB_CZ = 16.0                               # bulkhead opening centre height above the dock bottom (breadboard top at 13)
USB_SLOT = (13.0, 8.0)                      # clearance opening for the panel connector body; file to suit the part bought
USB_SCREW_PITCH = 17.0                      # MODDIY USB31-C-PM panel-mount USB-C extension: screw hole distance 17 mm
USB_SCREW_D = 3.4                           # M3 clearance
GX12_D = 12.2                               # optional keyed GX12 panel hole (alternative wired umbilical), coupon only

def _teardrop_x(r, x0, x1, y, z):
    """Hole through a wall normal to X, printed with the dock floor on the bed: round bottom, 45 deg roof (T4)."""
    c = cx(r, x0, x1, y, z)
    roof = px([(y-r/sqrt(2), z+r/sqrt(2)), (y, z+r*sqrt(2)), (y+r/sqrt(2), z+r/sqrt(2))], x0, x1)
    return c.union(roof)
def _slot_x(w, h, x0, x1, y, z):
    """Rounded-rectangle opening through an X-normal wall with a 45 deg roof, so no support is needed."""
    r = h/2
    s = box(x0, x1, y-w/2, y+w/2, z-r, z+r).union(cy(r, y-w/2, y+w/2, y-w/2+r, z)).union(cy(r, y-w/2, y+w/2, y+w/2-r, z))
    roof = px([(y-w/2, z+r), (y, z+r+w/2), (y+w/2, z+r)], x0, x1)
    return s.union(roof)
def link_dock():
    px0 = BB_L+2*DOCK_POCKET_C; py0 = BB_W+2*DOCK_POCKET_C
    x0 = -px0/2-DOCK_WALL; xi = px0/2                      # inner face of rear wall
    x1 = xi+USB_GAP+DOCK_REAR_T
    yh = py0/2+DOCK_WALL
    top = DOCK_FLOOR+7.0
    d = box(x0, x1, -yh, yh, 0, DOCK_FLOOR)
    d = d.union(box(x0, x0+DOCK_WALL, -yh, yh, 0, top)).union(box(x0, xi+USB_GAP, -yh, -yh+DOCK_WALL, 0, top)).union(box(x0, xi+USB_GAP, yh-DOCK_WALL, yh, 0, top))
    d = d.union(box(xi+USB_GAP, x1, -yh, yh, 0, 30.0))
    # breadboard pocket: 1.2 mm deep so the breadboard cannot slide
    d = d.cut(box(-px0/2, px0/2, -py0/2, py0/2, DOCK_FLOOR-1.2, DOCK_FLOOR+0.1))
    # USB-C bulkhead opening + two screw holes
    d = d.cut(_slot_x(USB_SLOT[0], USB_SLOT[1], xi+USB_GAP-1, x1+1, 0, USB_CZ))
    for y in (-USB_SCREW_PITCH/2, USB_SCREW_PITCH/2): d = d.cut(_teardrop_x(USB_SCREW_D/2, xi+USB_GAP-1, x1+1, y, USB_CZ))
    # zip-tie strain relief slots in the floor behind the breadboard, and a cable notch in the front wall for Dupont leads to the machine
    for y in (-9, 9): d = d.cut(box(xi+8, xi+11, y-1.6, y+1.6, -1, DOCK_FLOOR+1))
    d = d.cut(box(xi+8, xi+18, -1.6, 1.6, -1, DOCK_FLOOR+1))
    d = d.cut(box(x0-1, x0+DOCK_WALL+1, -12, 12, top-4.0, top+1))
    # side cable notches for the 12 V leads and motor leads
    for y0, y1 in ((-yh-1, -yh+DOCK_WALL+1), (yh-DOCK_WALL-1, yh+1)):
        d = d.cut(box(-40, -28, y0, y1, top-4.0, top+1)).cut(box(30, 42, y0, y1, top-4.0, top+1))
    return d
def link_coupon():
    """Bulkhead fit coupon: USB-C opening 12.5 / 13.0 / 13.5 wide, screw pitch 17, GX12 12.2 hole. Print flat, wall side up."""
    c = box(0, 70, 0, 30, 0, DOCK_REAR_T)
    for i, w in enumerate((12.5, 13.0, 13.5)):
        x = 12+i*23
        c = c.cut(box(x-w/2, x+w/2, 8-USB_SLOT[1]/2, 8+USB_SLOT[1]/2, -1, 9))
        for s in (-1, 1): c = c.cut(cz(USB_SCREW_D/2, -1, 9, x+s*USB_SCREW_PITCH/2, 21))
    return c
