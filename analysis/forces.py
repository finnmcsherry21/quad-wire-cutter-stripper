"""Hand-calculation model for cutting, stripping, traction and actuator margins. Writes forces.json and FORCES.md."""
import json, os, sys, numpy as np
from math import pi, sqrt, radians
R = os.path.abspath(os.path.join(os.path.dirname(__file__), "..")); sys.path.insert(0, R+"/cad")
import model as M
# --- assumptions (change here) ------------------------------------------------------------------
UTS = 250.0        # MPa, soft copper; cut force taken as full conductor area x UTS (conservative for a progressive V cut)
TAU = {"PVC": .35, "silicone": .15}     # MPa, insulation-to-conductor bond over the slug length (assumed)
SIG = {"PVC": 15.0, "silicone": 8.0}    # MPa, tear strength of insulation left uncut (assumed)
MU = 0.7           # toothed MK8 wheel on insulation (assumed; bench-test)
STALL = 0.92       # N m, MG996R at 6 V (9.4 kgf cm datasheet class)
ETA = 0.85         # cam, bearings, pivots
T_FEED = 0.25      # N m, usable NEMA 17 torque at low speed on an A4988 at ~1 A (motor label unknown)
MS_STALL = 0.176   # N m, MS18 at 5 V (1.8 kgf cm class)
# AWG: solid area mm2, stranded conductor OD, UL1007 PVC OD (inch sheet), typical silicone OD
W = {26: (.128, .48, 1.30, 1.5), 24: (.205, .61, 1.42, 1.6), 22: (.326, .76, 1.60, 1.7), 20: (.518, .92, 1.78, 1.8), 18: (.823, 1.20, 2.03, 2.3), 16: (1.31, 1.50, 2.34, 3.0)}
BITE = {26: 10, 24: 10, 22: 10, 20: 10, 18: 5, 16: 5}
CLR = 0.04         # mm radial clearance between edge and conductor
a = np.arange(3, 165.01, .25); s = np.array([M.cam_s(x) for x in a]); ds = -np.gradient(s, np.radians(a))/1000    # m/rad per jaw
OUT = []
def residual(r, Ro, sv):
    """Insulation area the closed V square leaves uncut (numerical)."""
    g = np.linspace(-Ro, Ro, 900); X, Y = np.meshgrid(g, g); d = np.hypot(X, Y); ins = (d > r) & (d < Ro)
    return (ins & (np.abs(X)+np.abs(Y) < sv)).sum()*(g[1]-g[0])**2
def preload(od):
    """Idler force from the spring; moment balance about the pinch pivot."""
    ph = M.arm_phi_for_wire(od); c = M.SPR_C1+M.TAIL*np.sin(ph); return M.SPR_K*c*M.TAIL/M.PX, c
for g, (A, dc, op, osil) in W.items():
    F = A*UTS; z = s <= sqrt(2)*dc/2; T = (F*2*ds[z]).max()
    sp = 2*42*9.2/40*ds[z].max()*M.VB/M.VP         # jaw return spring reflected to the cam
    T = (T+sp)/ETA; r = dc/2+CLR; sv = sqrt(2)*r; k = float(np.interp(-sv, -s, a))
    row = dict(awg=g, area=A, cond=dc, od_pvc=op, od_sil=osil, F_cut=F, T_cam=T, m_cut=STALL/T, gap=2*sv, half=sv, servo=k, bite=BITE[g])
    for m, od in (("PVC", op), ("silicone", osil)):
        t = od/2-dc/2; Lb = BITE[g]
        pull = TAU[m]*pi*dc*Lb + SIG[m]*residual(r, od/2, sv) + 2*(M.BT+.1)*t*SIG[m]*.6
        N, c = preload(od); row[m] = dict(pull=pull, N=N, grip=MU*N, m_grip=MU*N/pull, m_motor=T_FEED/(pull*M.HOB_R/1000), pull20=pull+TAU[m]*pi*dc*(20-Lb))
    OUT.append(row)
# single numbers
F16 = OUT[-1]["F_cut"]; Fc = F16*M.VP/M.VB; Lb = 10e-3; Es = 2.75e9/(1-.35**2); Rc = 1/(1/6.5+1/19)*1e-3
hertz = sqrt(Fc/Lb*Es/(pi*Rc))/1e6; pin = (F16+Fc)/2/(6*4.5)
lift_c = np.linspace(M.SPR_C1, M.SPR_C1+M.TAIL*np.sin(M.lift_phi(150)), 50); Tl = (M.SPR_K*lift_c.max())*(13.2-7)/radians(150)/1000
spm = 200*16/(2*pi*M.HOB_R)
X = dict(hertz=hertz, pin_bearing=pin, T_lift=Tl, m_lift=MS_STALL/Tl, spring_max=lift_c.max(), step_mm=1/spm, Fc=Fc, arm_bend=Fc*23/(20.7*10.6**2/6),
         min_len={L: M.D_DN+2*L+4 for L in (10, 15, 20)}, gap_per_deg=float(2*np.interp(60, a, ds)*1000*radians(1)))
json.dump(dict(rows=OUT, misc=X), open(R+"/analysis/forces.json", "w"), indent=1, default=float)
L = ["# Force and torque check", "", "Hand calculations on the CAD geometry. Material strengths, grip and motor torque are assumptions listed at the top of `forces.py`. Nothing here is measured yet.", "",
     "| AWG | Conductor mm | Cut force N | Blade servo N m | Cut margin | V gap at strip mm | Servo angle | Bite mm |", "|---|---|---|---|---|---|---|---|"]
for r in OUT: L.append(f"| {r['awg']} | {r['cond']:.2f} | {r['F_cut']:.0f} | {r['T_cam']:.2f} | {r['m_cut']:.1f}x | {r['gap']:.2f} | {r['servo']:.0f} deg | {r['bite']:g} |")
L += ["", "| AWG | Jacket | OD mm | Pull per bite N | Pinch N | Grip N | Grip margin | Motor margin | Pull if stripped 20 mm in one go N |", "|---|---|---|---|---|---|---|---|---|"]
for r in OUT:
    for m, od in (("PVC", r["od_pvc"]), ("silicone", r["od_sil"])):
        v = r[m]; L.append(f"| {r['awg']} | {m} | {od:.2f} | {v['pull']:.1f} | {v['N']:.0f} | {v['grip']:.0f} | {v['m_grip']:.1f}x | {v['m_motor']:.1f}x | {v['pull20']:.0f} |")
L += ["", f"- Follower load at 16 AWG: {Fc:.0f} N per jaw. Line contact on the PLA cam: {hertz:.0f} MPa peak. Grease the cam and inspect it.", f"- Pivot pin bearing stress in the frame plates: {pin:.1f} MPa. Jaw bending stress: {X['arm_bend']:.0f} MPa.",
      f"- Pinch lift torque: {Tl:.3f} N m, {X['m_lift']:.1f}x margin on an MS18. Spring squeeze at full lift: {X['spring_max']:.1f} mm of 20 mm.", f"- Feed resolution: {X['step_mm']*1000:.1f} um per 1/16 step. V-gap change near the strip settings: {X['gap_per_deg']:.3f} mm per servo degree.",
      f"- Shortest finished wire: {X['min_len'][10]:.0f} mm with 10 mm strips, {X['min_len'][20]:.0f} mm with 20 mm strips."]
open(R+"/analysis/FORCES.md", "w").write("\n".join(L)+"\n"); print("\n".join(L))
