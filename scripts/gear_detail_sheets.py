# Purpose: detailed gear drawings for the gripper on the 40 x 40 mount: full gear with reference
#          circles, one-tooth close-up with dimensions, involute point tables for CATIA sketches,
#          a meshing check of pinion + gear A + gear B, and a CATIA step-by-step sheet.
# Example values (assumptions): module 0.75, 20 deg pressure angle, finger gears z24 (x = 0),
#          servo pinion z12 with profile shift x = +0.3 to avoid undercut.
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parents[1] / "cad" / "concept"
ALPHA = math.radians(20.0)
M = 0.75
FACE = 8.0
PIVOT = 9.0          # finger pivots at x = +-9
PIN_X = -10.0        # servo shaft x (MG996R shaft 10 mm from body end)


def inv(a):
    return math.tan(a) - a


def gear_data(z, x):
    d = M * z
    db = d * math.cos(ALPHA)
    da = d + 2 * M * (1 + x)
    df = d - 2 * M * (1.25 - x)
    p = math.pi * M
    s = M * (math.pi / 2 + 2 * x * math.tan(ALPHA))
    ra, rb, r = da / 2, db / 2, d / 2
    psi = s / (2 * r)
    a_a = math.acos(rb / ra)
    s_tip = 2 * ra * (psi + inv(ALPHA) - inv(a_a))
    return dict(z=z, x=x, m=M, d=d, db=db, da=da, df=df, p=p, s=s, ha=M * (1 + x), hf=M * (1.25 - x),
                s_tip=s_tip, fillet=0.38 * M, psi=psi)


def flank(g, n=8):
    """right flank of a tooth centred on +y, from the root to the tip: list of (x, y)"""
    rb, ra, rf = g["db"] / 2, g["da"] / 2, g["df"] / 2
    pts = []
    r_start = max(rb, rf)
    th_b = g["psi"] + inv(ALPHA) - inv(math.acos(min(1.0, rb / r_start)))
    if rf < rb:
        pts.append((rf * math.sin(th_b), rf * math.cos(th_b)))
    for i in range(n):
        r = r_start + (ra - r_start) * i / (n - 1)
        th = g["psi"] + inv(ALPHA) - inv(math.acos(min(1.0, rb / r)))
        pts.append((r * math.sin(th), r * math.cos(th)))
    return pts


def outline(g, rot=0.0, centre=(0.0, 0.0)):
    fl = flank(g)
    # one tooth, counter-clockwise: right root -> right tip -> left tip -> left root
    tooth = fl + [(-x, y) for x, y in reversed(fl)]
    pts = []
    for k in range(g["z"]):
        a = 2 * math.pi * k / g["z"] + rot
        ca, sa = math.cos(a), math.sin(a)
        for x, y in tooth:
            pts.append((centre[0] + x * ca - y * sa, centre[1] + x * sa + y * ca))
    return pts


gA = gear_data(24, 0.0)
gP = gear_data(12, 0.3)

# working centre distance pinion - gear A (x1 + x2 = 0.3)
x_sum = gP["x"] + gA["x"]
inv_w = 2 * math.tan(ALPHA) * x_sum / (gP["z"] + gA["z"]) + inv(ALPHA)
lo, hi = ALPHA, math.radians(30)
for _ in range(60):
    mid = (lo + hi) / 2
    lo, hi = (mid, hi) if inv(mid) < inv_w else (lo, mid)
a_w_ang = (lo + hi) / 2
a0 = M * (gP["z"] + gA["z"]) / 2
a_w = a0 * math.cos(ALPHA) / math.cos(a_w_ang)
pin_z = math.sqrt(a_w**2 - (PIN_X + PIVOT) ** 2)
pin_ang = math.degrees(math.atan2(pin_z, PIN_X + PIVOT))
# standard tip clearance reduction for shifted pair
tip_reduction = (x_sum - (a_w - a0) / M) * M

data = {
    "gear_A_B": {k: round(v, 4) if isinstance(v, float) else v for k, v in gA.items()},
    "pinion": {k: round(v, 4) if isinstance(v, float) else v for k, v in gP.items()},
    "A_B_centre_distance_mm": 2 * PIVOT,
    "pinion_A_standard_centre_mm": a0,
    "pinion_A_working_centre_mm": round(a_w, 3),
    "working_pressure_angle_deg": round(math.degrees(a_w_ang), 2),
    "pinion_centre_mm": [PIN_X, round(pin_z, 3)],
    "pinion_angle_from_A_deg": round(pin_ang, 2),
    "tip_diameter_reduction_each_mm": round(2 * tip_reduction, 3),
    "flank_A_root_to_tip": [[round(x, 3), round(y, 3)] for x, y in flank(gA)],
    "flank_pinion_root_to_tip": [[round(x, 3), round(y, 3)] for x, y in flank(gP)],
}
(Path(__file__).parent / "gear_detail.json").write_text(json.dumps(data, indent=2))
for k, v in data.items():
    print(k, v)


def circ(ax, c, r, **kw):
    ax.add_patch(plt.Circle(c, r, fill=False, **kw))


def detail_sheet(g, name, fname, bore_text, extra):
    fig = plt.figure(figsize=(16.5, 10))
    gs = fig.add_gridspec(2, 3, width_ratios=[1.2, 1.2, 1])
    # full gear
    ax = fig.add_subplot(gs[:, 0])
    ax.add_patch(plt.Polygon(outline(g), fc="#f3c9a8", ec="k", lw=0.6))
    for key, col, lab in [("da", "r", "outside"), ("d", "b", "pitch"), ("db", "g", "base"), ("df", "m", "root")]:
        circ(ax, (0, 0), g[key] / 2, ec=col, ls="--", lw=0.8)
        ang = {"da": 60, "d": 35, "db": 10, "df": -15}[key]
        rr = g[key] / 2
        ax.annotate(f"{lab} dia {g[key]:.3f}", (rr * math.cos(math.radians(ang)), rr * math.sin(math.radians(ang))),
                    (g["da"] / 2 + 1.5, (g["da"] / 2) * math.sin(math.radians(ang)) + 2),
                    color=col, fontsize=8, arrowprops=dict(arrowstyle="->", color=col, lw=0.6))
    circ(ax, (0, 0), extra["bore"] / 2, ec="k", lw=1)
    ax.plot([0, 0], [-g["da"] / 2 - 1, g["da"] / 2 + 1], "k-.", lw=0.5)
    ax.plot([-g["da"] / 2 - 1, g["da"] / 2 + 1], [0, 0], "k-.", lw=0.5)
    ax.text(0, -extra["bore"] / 2 - 1.2, bore_text, ha="center", fontsize=7.5)
    lim = g["da"] / 2 + 7
    ax.set_xlim(-lim + 2, lim + 6); ax.set_ylim(-lim, lim); ax.set_aspect("equal"); ax.grid(alpha=0.15)
    ax.set_title(f"{name}: full gear (tooth on +y axis)", fontsize=10)

    # tooth close-up
    ax = fig.add_subplot(gs[:, 1])
    pts = outline(g)
    n_t = len(pts) // g["z"]
    tooth_pts = pts[:n_t]
    nb = [pts[(k) % len(pts)] for k in range(len(pts) - n_t, len(pts))] + tooth_pts + pts[n_t:2 * n_t]
    ax.add_patch(plt.Polygon(pts, fc="#f3c9a8", ec="k", lw=0.8))
    for key, col in [("da", "r"), ("d", "b"), ("db", "g"), ("df", "m")]:
        circ(ax, (0, 0), g[key] / 2, ec=col, ls="--", lw=0.8)
    fl = flank(g)
    for i, (x, y) in enumerate(fl):
        ax.plot(x, y, "ko", ms=3)
        ax.text(x + 0.05, y, f" P{i+1}", fontsize=7, va="center")
    r = g["d"] / 2
    # tooth thickness on pitch circle
    th = g["psi"]
    ax.annotate("", (-r * math.sin(th), r * math.cos(th)), (r * math.sin(th), r * math.cos(th)),
                arrowprops=dict(arrowstyle="<->", lw=0.7, color="b"))
    ax.text(0, r + 0.12, f"s = {g['s']:.3f} (on pitch circle)", ha="center", fontsize=7.5, color="b")
    # pitch p between tooth centres
    a2 = 2 * math.pi / g["z"]
    ax.plot([0, -r * 1.25 * math.sin(a2)], [0, r * 1.25 * math.cos(a2)], "k:", lw=0.6)
    ax.plot([0, 0], [0, r * 1.25], "k:", lw=0.6)
    ax.text(-r * 0.5 * math.sin(a2 / 2) - 0.6, r * 1.2, f"tooth pitch\n{360/g['z']:.1f} deg\n(p = {g['p']:.3f} on pitch circle)",
            fontsize=7, ha="right")
    # addendum / dedendum
    xx = g["da"] / 2 * math.sin(0.5) + 0.3
    ax.annotate("", (0.9, g["d"] / 2), (0.9, g["da"] / 2), arrowprops=dict(arrowstyle="<->", lw=0.7, color="r"))
    ax.text(1.0, (g["d"] + g["da"]) / 4, f"addendum {g['ha']:.3f}", fontsize=7, color="r", va="center")
    ax.annotate("", (0.9, g["df"] / 2), (0.9, g["d"] / 2), arrowprops=dict(arrowstyle="<->", lw=0.7, color="m"))
    ax.text(1.0, (g["d"] + g["df"]) / 4, f"dedendum {g['hf']:.3f}", fontsize=7, color="m", va="center")
    ax.text(0, g["da"] / 2 + 0.15, f"tip land {g['s_tip']:.3f}", ha="center", fontsize=7, color="r")
    ax.set_xlim(-2.6, 2.6); ax.set_ylim(g["df"] / 2 - 0.6, g["da"] / 2 + 0.7)
    ax.set_aspect("equal"); ax.grid(alpha=0.2)
    ax.set_title(f"{name}: one tooth, involute flank points P1..P{len(fl)}", fontsize=10)

    # table of data
    ax = fig.add_subplot(gs[0, 2]); ax.axis("off")
    rows = [["Module m", f"{g['m']}"], ["Teeth z", f"{g['z']}"], ["Pressure angle", "20 deg"],
            ["Profile shift x", f"{g['x']:+.2f}"], ["Pitch dia d = m z", f"{g['d']:.3f}"],
            ["Base dia d cos20", f"{g['db']:.3f}"], ["Outside dia d + 2m(1+x)", f"{g['da']:.3f}"],
            ["Root dia d - 2m(1.25-x)", f"{g['df']:.3f}"], ["Circular pitch p = pi m", f"{g['p']:.3f}"],
            ["Tooth thick. s = m(pi/2 + 2x tan20)", f"{g['s']:.3f}"], ["Tip land", f"{g['s_tip']:.3f}"],
            ["Root fillet r = 0.38 m", f"{g['fillet']:.3f}"], ["Face width b", f"{FACE:.0f}"]]
    rows += extra["rows"]
    t = ax.table(cellText=rows, colLabels=["Parameter", "Value (mm)"], loc="upper center", cellLoc="left",
                 colWidths=[0.68, 0.32])
    t.auto_set_font_size(False); t.set_fontsize(8); t.scale(1, 1.32)
    ax.set_title("Gear data", fontsize=10)

    # flank point table
    ax = fig.add_subplot(gs[1, 2]); ax.axis("off")
    rows = [[f"P{i+1}", f"{x:.3f}", f"{y:.3f}", f"{-x:.3f}"] for i, (x, y) in enumerate(fl)]
    t = ax.table(cellText=rows, colLabels=["Point", "x right flank", "y", "x left flank"], loc="upper center",
                 cellLoc="center")
    t.auto_set_font_size(False); t.set_fontsize(8); t.scale(1, 1.3)
    ax.set_title("Flank points, gear centre at (0, 0), tooth on +y\n(spline through P1..Pn, mirror about the y axis)",
                 fontsize=9)
    fig.suptitle(f"{name} - detail drawing (example values, mm)", fontsize=12)
    fig.tight_layout()
    fig.savefig(OUT / fname, dpi=130)
    plt.close(fig)


detail_sheet(gA, "Finger gear A / B (m 0.75, z 24)", "gear_A_detail.png",
             "bore dia 3 (finger pin), keyed or pinned to the finger",
             dict(bore=3.0, rows=[["Centre distance A-B", f"{2*PIVOT:.3f}"], ["Mates with", "gear B, pinion"]]))
detail_sheet(gP, "Servo pinion (m 0.75, z 12, x +0.3)", "gear_pinion_detail.png",
             "bore to suit the MG996R output (measure your horn)",
             dict(bore=4.0, rows=[["Working centre to gear A", f"{a_w:.3f}"],
                                  ["Working pressure angle", f"{math.degrees(a_w_ang):.2f} deg"]]))

# ---------------- meshing check ----------------
fig, ax = plt.subplots(figsize=(10, 9))
ax.add_patch(plt.Polygon(outline(gA, rot=math.radians(-90 + pin_ang), centre=(-PIVOT, 0)), fc="#f3c9a8", ec="k", lw=0.6))
ax.add_patch(plt.Polygon(outline(gA, rot=math.radians(pin_ang + 7.5), centre=(PIVOT, 0)), fc="#f3c9a8", ec="k", lw=0.6))
ax.add_patch(plt.Polygon(outline(gP, rot=math.radians(pin_ang + 90 + 15), centre=(PIN_X, pin_z)), fc="#e8a0a0", ec="k", lw=0.6))
for c, g in [((-PIVOT, 0), gA), ((PIVOT, 0), gA), ((PIN_X, pin_z), gP)]:
    circ(ax, c, g["d"] / 2, ec="b", ls="--", lw=0.6)
    ax.plot(*c, "k+", ms=8)
ax.plot([-PIVOT, PIVOT], [0, 0], "r-", lw=0.8)
ax.text(0, -1.2, f"A-B {2*PIVOT:.1f}", color="r", ha="center", fontsize=9)
ax.plot([-PIVOT, PIN_X], [0, pin_z], "r-", lw=0.8)
ax.text(PIN_X - 6.5, pin_z / 2, f"pinion-A {a_w:.3f}\n(standard 13.5 + shift)", color="r", fontsize=8.5)
ax.text(PIN_X + 6.5, pin_z + 1, f"pinion centre ({PIN_X:.0f}, {pin_z:.2f})", fontsize=8.5)
ax.text(-PIVOT, -12, "gear A (-9, 0)\nturns with finger A", ha="center", fontsize=8.5)
ax.text(PIVOT, -12, "gear B (+9, 0)\nturns with finger B", ha="center", fontsize=8.5)
ax.annotate("", (-PIVOT + 4, 0.6), (-PIVOT + 4 * math.cos(math.radians(pin_ang)) + 0.4, 4 * math.sin(math.radians(pin_ang))),
            arrowprops=dict(arrowstyle="-", lw=0.5))
ax.text(-PIVOT + 2.5, 3, f"{pin_ang:.1f} deg", fontsize=8)
ax.text(-20, 22, "Ratio pinion : finger = 12 : 24 = 1 : 2 (servo 60 deg -> fingers 30 deg)\n"
        "A and B mesh 1 : 1 and turn in opposite directions -> fingers open symmetrically", fontsize=9)
ax.set_xlim(-22, 22); ax.set_ylim(-15, 26); ax.set_aspect("equal"); ax.grid(alpha=0.15)
ax.set_title("Meshing check (front view, z = 0 at the finger pivots)", fontsize=11)
fig.tight_layout()
fig.savefig(OUT / "gear_mesh_check.png", dpi=140)
plt.close(fig)

# ---------------- CATIA steps ----------------
fig = plt.figure(figsize=(16.5, 10.5))
g = gA
fl = flank(g)
steps = [
    ("1. Parameters (Knowledge: f(x))",
     "Create parameters:\n  m = 0.75mm   z = 24   alpha = 20deg\n  x = 0        b = 8mm\n\n"
     "Formulas:\n  d  = m*z\n  db = d*cos(alpha)\n  da = d + 2*m*(1+x)\n  df = d - 2*m*(1.25-x)\n\n"
     "Pinion: z = 12, x = 0.3"),
    ("2. Sketch on the gear plane", "4 construction circles at the origin:\nda (red), d (blue), db (green), df (magenta).\n"
     "Link the diameters to the parameters.\nDraw the V axis as the tooth centre line."),
    ("3. One tooth flank", "Spline through P1..P9 (detail sheet table),\nor a 3-point arc P1 - pitch point - P9\n"
     "(close enough for the simulation)."),
    ("4. Mirror + close", "Mirror the flank about the V axis.\nClose with the tip arc on da and a\n"
     "short line on df. Optional root fillet r 0.285."),
    ("5. Pad + pattern", "Pad a disc of dia df by b = 8.\nPad the tooth profile by 8.\n"
     "Circular Pattern of the tooth: z instances,\n360/z spacing, axis = gear axis."),
    ("6. Bore, hub, finger", "Pocket the bore dia 3.\nFinger + gear: one part (Add the bodies),\n"
     "or separate parts joined by a Rigid joint\nin Motion Design."),
]
for i, (title, body) in enumerate(steps):
    ax = fig.add_subplot(2, 3, i + 1)
    ax.set_aspect("equal"); ax.grid(alpha=0.15)
    R = g["da"] / 2 + 0.8
    if i >= 1:
        for key, col in [("da", "r"), ("d", "b"), ("db", "g"), ("df", "m")]:
            circ(ax, (0, 0), g[key] / 2, ec=col, ls="--", lw=0.6)
        ax.plot([0, 0], [-R, R], "k-.", lw=0.4)
    if i == 2:
        ax.plot([p[0] for p in fl], [p[1] for p in fl], "b-o", ms=2.5)
    if i == 3:
        tooth = [(-x, y) for x, y in fl] + list(reversed(fl))
        ax.add_patch(plt.Polygon(tooth, fc="#f3c9a8", ec="k"))
    if i == 4 or i == 5:
        ax.add_patch(plt.Polygon(outline(g), fc="#f3c9a8", ec="k", lw=0.5))
    if i == 5:
        circ(ax, (0, 0), 1.5, ec="k", lw=1)
        ax.add_patch(plt.Polygon([(-3, 4), (3, 4), (2, -6), (2, -17.24), (5.5, -20.74), (5.5, -23.24), (-3, -23.24)],
                                 fc="#c6d4ea", ec="k", alpha=0.7))
    if i == 0:
        ax.axis("off")
    if i in (2, 3):
        ax.set_xlim(-2.5, 2.5); ax.set_ylim(g["df"] / 2 - 0.5, g["da"] / 2 + 0.5)
    elif i == 5:
        ax.set_xlim(-12, 12); ax.set_ylim(-25, 11)
    elif i > 0:
        ax.set_xlim(-R, R); ax.set_ylim(-R, R)
    ax.set_xticks([]); ax.set_yticks([])
    ax.set_title(title, fontsize=10, loc="left")
    ax.text(0.0, -0.03 if i else 0.85, body, transform=ax.transAxes, va="top", fontsize=8.5, family="monospace")
fig.suptitle("Building the gears in CATIA Part Design (shown for gear A: m 0.75, z 24). "
             "Same steps for the pinion with z = 12, x = +0.3", fontsize=11)
fig.tight_layout(rect=(0, 0.03, 1, 0.97))
fig.subplots_adjust(hspace=0.45)
fig.savefig(OUT / "gear_catia_steps.png", dpi=130)
plt.close(fig)
print("saved gear_A_detail.png, gear_pinion_detail.png, gear_mesh_check.png, gear_catia_steps.png")
