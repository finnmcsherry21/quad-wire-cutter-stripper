"""Checks that forces.py does not cover: does the cut finish with flexible jaws, blade stress, servo accuracy, heat, power, vibration, wear.
Units N, mm, MPa, s, W. python analysis/engineering.py -> engineering.json, plots/  (needs numpy, matplotlib)"""
import json, pathlib, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
H = pathlib.Path(__file__).parent; (H/"plots").mkdir(exist_ok=True); D = json.load(open(H/"forces.json")); rows, X = D["rows"], D["misc"]; R = {}; pi = np.pi
# ---- assumptions ----
UTS = 250.                       # MPa soft copper, same as forces.py. Hard-drawn or tinned wire can reach 400
E = {"25 % infill": 1650., "solid": 2750.}     # MPa, PLA. 1650 = 0.6 x datasheet bending modulus
VP, VB, OVER = 28., 40., .33     # blade-pivot, pivot-follower, cam overtravel past closed per jaw (cad/model.py)
SERVO = {"4.8 V": .92, "6 V": 1.08}            # N m stall, 9.4 and 11 kgf cm
# ---- 1. jaw stiffness at the blade, one jaw: follower arm + nose arm as cantilevers from the pivot ----
def jaw_k(e, h=10.6):
    d_f = (VP/VB)*VB**3/(3*e*20.7*h**3/12)*(VP/VB)         # follower load = F VP/VB, seen back at the blade
    d_n = VP**3/(3*e*10.3*21**3/12); return 1/(d_f+d_n)
def remain(r, s, A):                                       # copper left inside the closing square |y|+|z| < s
    g = np.linspace(-r, r, 401); Y, Z = np.meshgrid(g, g); c = Y**2+Z**2 < r*r; return A*(c & (abs(Y)+abs(Z) < s)).sum()/c.sum()
R["jaw_k_N_mm"] = {k: jaw_k(v) for k, v in E.items()}; R["cut"] = []; curves = {}
for r in rows:
    rc = r["cond"]/2; s = np.linspace(0, rc*2**.5, 80); F = UTS*np.array([remain(rc, x, r["area"]) for x in s]); curves[r["awg"]] = (s, F)
    need = (F/(s+OVER)).max()    # the jaw spring line k (s + overtravel) must stay above F(s) or the blades stall short
    b = r["cond"]+2*1.8; t = .5
    R["cut"].append(dict(awg=r["awg"], F=r["F_cut"], k_needed=need, stiffness_margin={k: v/need for k, v in R["jaw_k_N_mm"].items()}, servo_margin={k: v/r["T_cam"] for k, v in SERVO.items()},
        blade_bend_MPa=6*(r["F_cut"]*.3)/(b*t*t), blade_edge_MPa=r["F_cut"]/(r["cond"]*t)))
R["blade"] = dict(stickout_mm=2.55*2**.5/2, buckling_MPa=pi**2*2e5*.5**2/12/(4*1.8**2), assumed_yield_MPa=1800)
# ---- 2. cam contact and bearing stress ----
R["cam"] = dict(hertz_MPa={str(r["awg"]): X["hertz"]*(r["F_cut"]/rows[-1]["F_cut"])**.5 for r in rows}, first_yield_MPa=1.6*60, jaw_bend_MPa=X["arm_bend"], pin_MPa=X["pin_bearing"])
# ---- 3. servo accuracy against the 0.04 mm clearance to the conductor ----
per = X["gap_per_deg"]/2/2**.5   # each edge moves this far toward the wire per servo degree
R["nick"] = dict(edge_mm_per_deg=per, deadband_deg=.5, gear_play_deg=1.0, error_mm=1.5*per, clearance_mm=.04, margin=.04/(1.5*per))
# ---- 4. stripping at 0.7 A ----
T07 = .25*.7; pull = max(max(r["PVC"]["pull"], r["silicone"]["pull"]) for r in rows)
R["feed"] = dict(vref_V=.7*.8, motor_mNm=T07*1000, worst_pull_N=pull, margin=T07/(pull*5e-3), worst_grip=min(r["PVC"]["m_grip"] for r in rows))
# ---- 5. heat and power ----
Rth = 1/.103
R["heat"] = {f"{i} A": dict(copper_W=i*i*1.5, held_30C=30+i*i*1.5*Rth) for i in (.7, 1.0)}
eta = .85; jaw_stall = 2.5
R["power"] = dict(motors_A=2*(.7**2*1.5+.4)/12, jaw_stall_A=jaw_stall*6/eta/12, small_stall_A=.7*5.2/eta/12, jaw_buck_loss_W=jaw_stall*6*(1/eta-1))
P = R["power"]; P["worst_one_servo_A"] = P["motors_A"]+P["jaw_stall_A"]+.15; P["everything_stalled_A"] = P["motors_A"]+P["jaw_stall_A"]+3*P["small_stall_A"]
# ---- 6. cycle time and energy, firmware speeds ----
def mv(d, v, a=300.): d = abs(d); return 2*(d/a)**.5 if d < v*v/a else d/v+v/a
def cycle(L, S, bite, deg):
    n = int(np.ceil(S/bite-1e-3)); b = S/n; jaw = 2*(deg/180+.12); x = -25; t = .8
    for k in range(1, n+1): t += mv(k*b-x, 40)+mv(k*b+3, 8)+jaw; x = -3
    t += mv(34+S-x, 40)+.8+mv(L-34-S, 40)+166/90+.27+166/180+.12+mv(25, 40); q = 0
    for k in range(1, n+1): t += mv(k*b+q, 40)+mv(k*b+3, 8)+jaw; q = 3
    return t+mv(42, 40)+.8
R["cycle_s"] = {str(r["awg"]): cycle(100, 10, r["bite"], r["servo"]) for r in rows}
W = 2*(.7**2*1.5+.4)+1.2+6*.4/eta; R["power"]["average_W"] = W; R["wires_per_charge"] = 58*3600*.8/(W*R["cycle_s"]["22"])
# ---- 7. vibration: pinch arm on its spring, against motor full steps ----
k_t = 4.2*23**2/1000                                    # N m/rad
I = 4e-3*(23e-3)**2/3*3+7e-3*(14e-3)**2+5e-3*(18e-3)**2 # kg m2: arm, bearing and axle at the idler, tail
f = (k_t/I)**.5/2/pi; fs = lambda v: v/(2*pi*5)*200
R["vibration"] = dict(pinch_arm_Hz=f, full_step_Hz={"strip 8 mm/s": fs(8), "strip 15 mm/s": fs(15), "feed 40 mm/s": fs(40)}, bearing_opens_at_g=34/(12e-3*9.81))
# ---- 8. wear, Archard k = 5e-5 mm3/(N m), dry PLA (assumed) ----
kw = 5e-5; R["wear_after_10000"] = dict(guide_groove_mm=kw*1*.25*1e4/(13.3*.5), pivot_hole_mm=kw*(rows[-1]["F_cut"]+X["Fc"])*3e-3*.28*1e4/(6*20.7))
json.dump(R, open(H/"engineering.json", "w"), indent=1, default=float); print(json.dumps(R, indent=None, default=float))
# ---- plots ----
g = [str(r["awg"]) for r in rows]; x = np.arange(6); f1, ax = plt.subplots(1, 2, figsize=(11, 4))
s, F = curves[16]; ax[0].plot(s, F, "k", label="copper left to cut, 16 AWG"); s18, F18 = curves[18]; ax[0].plot(s18, F18, "grey", label="18 AWG")
for (n, k), c in zip(R["jaw_k_N_mm"].items(), ("tab:red", "tab:green")): ax[0].plot(s, k*(s+OVER), c=c, label=f"jaw push available, {n}")
ax[0].set(xlabel="half gap still to close, mm", ylabel="force per jaw, N", title="The cut finishes only if the jaw line stays above", ylim=(0, 520)); ax[0].legend(fontsize=8)
for i, (n, c) in enumerate((("25 % infill", "tab:red"), ("solid", "tab:green"))): ax[1].bar(x+i*.27-.27, [q["stiffness_margin"][n] for q in R["cut"]], .26, color=c, label=f"jaw stiffness, {n}")
ax[1].bar(x+.27, [q["servo_margin"]["4.8 V"] for q in R["cut"]], .26, color="tab:blue", label="servo torque, 4.8 V rating"); ax[1].axhline(1, c="k", lw=.8); ax[1].set_yscale("log"); ax[1].set_yticks([1, 1.5, 2, 3, 5, 10], ["1", "1.5", "2", "3", "5", "10"]); ax[1].minorticks_off()
ax[1].set(xticks=x, xticklabels=g, xlabel="AWG", ylabel="margin (1 = just works)", title="Cutting margin"); ax[1].legend(fontsize=8); plt.tight_layout(); plt.savefig(H/"plots"/"cutting.png", dpi=130)
f2, ax = plt.subplots(1, 2, figsize=(11, 4))
ax[0].bar(x-.2, [r["PVC"]["m_grip"] for r in rows], .38, label="feed wheel grip"); ax[0].bar(x+.2, [r["PVC"]["m_motor"]*.7 for r in rows], .38, label="motor torque at 0.7 A"); ax[0].axhline(1, c="k", lw=.8)
ax[0].set(xticks=x, xticklabels=g, xlabel="AWG, PVC", ylabel="margin", title="Stripping margin"); ax[0].legend(fontsize=8)
v = np.linspace(2, 45, 100); ax[1].plot(v, fs(v), label="motor full steps"); ax[1].axhspan(f*.7, f*1.3, color="tab:red", alpha=.15); ax[1].axhline(f, c="tab:red", label=f"pinch arm, about {f:.0f} Hz")
for q, n in ((8, "strip"), (40, "feed")): ax[1].plot(q, fs(q), "ko"); ax[1].annotate(f"{n}, {q} mm/s", (q, fs(q)), (q-9 if q > 20 else q+2, fs(q)-(0 if q > 20 else 12)), fontsize=8)
ax[1].set(xlabel="wire speed, mm/s", ylabel="Hz", title="Wire speed against pinch arm resonance"); ax[1].legend(fontsize=8); plt.tight_layout(); plt.savefig(H/"plots"/"stripping_and_vibration.png", dpi=130)
