# Purpose: (1) clearance check of the bracket rear plate against the servo, pinion, gears and top
#          plate, with a revised rear plate drawing and a section through the servo shaft;
#          (2) step-by-step 3D assembly images of the parallelogram gripper.
# Servo dimensions marked MEASURE are typical MG996R values (assumptions) - measure the real servo.
import json
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import parallelogram_gripper as pg  # noqa: E402

OUT = HERE.parent / "cad" / "assembly_steps"
OUT.mkdir(parents=True, exist_ok=True)

H = pg.MOUNT / 2
ZT = pg.Z_TOP
PX, PZ = pg.P_pin
th0 = pg.th0

# ---------------- servo (MEASURE) ----------------
S_L, S_W = pg.SERVO["L"], pg.SERVO["W"]
S_X0 = PX - pg.SERVO["shaft_from_end"]
S_CX = S_X0 + S_L / 2
BOSS_H = 1.5            # MEASURE: raised boss around the spline, above the case top
SPLINE_L = 4.0          # MEASURE: spline length above the boss
SPLINE_D = 5.8          # MEASURE: 25T spline outside dia
H_F = 10.0              # MEASURE: case top to ear-flange top face = standoff length
EAR_DX, EAR_DZ = 49.5 / 2, 10.0 / 2       # MEASURE: ear hole pattern 49.5 x 10
EAR_SPAN = 54.0         # MEASURE: ear flange length
EARS = [(S_CX + sx * EAR_DX, PZ + sz * EAR_DZ) for sx in (-1, 1) for sz in (-1, 1)]

# ---------------- rear plate (revised) ----------------
Y0, Y1 = pg.Y_PLATE
BAND = (PZ - 9.0, PZ + 9.0)
RW = (S_CX - EAR_DX - 4.0, S_CX + EAR_DX + 4.0)
PLATE_BOT = -14.0
SHAFT_HOLE = 11.0       # was 8: clears the boss and the pinion hub
HUB_D, NECK_D = 10.0, 7.0
Y_CASE_TOP = Y1                         # servo case top touches the plate back face
Y_BOSS_TOP = Y_CASE_TOP - BOSS_H
Y_SPLINE_TIP = Y_BOSS_TOP - SPLINE_L
HUB_Y = (Y0, Y_BOSS_TOP - 0.2)          # pinion hub inside the plate hole
NECK_Y = (pg.Y_GEAR[1], Y0)

REAR_POLY = [(-H, PLATE_BOT), (H, PLATE_BOT), (H, BAND[0]), (RW[1], BAND[0]), (RW[1], BAND[1]), (H, BAND[1]),
             (H, ZT), (-H, ZT), (-H, BAND[1]), (RW[0], BAND[1]), (RW[0], BAND[0]), (-H, BAND[0])]

gA_tip = pg.rf + pg.m
a_pin = math.dist(pg.G, pg.P_pin)
pin_tip = pg.calc.get("pinion_tip_radius_mm", 10.95 / 2)
checks = [
    ("Shaft hole edge to top plate underside", ZT - (PZ + SHAFT_HOLE / 2), "> 3"),
    ("Shaft hole edge to plate side edge (x = -20)", (PX - SHAFT_HOLE / 2) - (-H), "> 3"),
    ("Shaft hole edge to gear-A pin hole edge", math.dist(pg.P_pin, pg.G) - SHAFT_HOLE / 2 - 1.5, "> 3"),
    ("Gear pin hole edge to plate bottom", 0 - 1.5 - PLATE_BOT, "> 3"),
    ("Gear pin hole edge to plate side", H - (-pg.G[0]) - 1.5, "> 3"),
    ("Ear hole edge to band edge (z)", (BAND[1] - (PZ + EAR_DZ)) - 1.75, "> 1.5"),
    ("Ear hole edge to band end (x)", (RW[1] - EARS[3][0]) - 1.75, "> 1.5"),
    ("Servo case top to top plate underside", ZT - (PZ + S_W / 2), "> 1"),
    ("Gear face to rear plate (y)", Y0 - pg.Y_GEAR[1], "> 0.3"),
    ("Gear B tip to plate side (x)", H - (-pg.G[0] + gA_tip), "> 0.5"),
    ("Gear tip to plate bottom (z)", -gA_tip - PLATE_BOT, "> 2"),
    ("Pinion neck to gear A tip circle (radial)", a_pin - gA_tip - NECK_D / 2, "> 0.2"),
    ("Pinion hub to shaft hole (radial)", (SHAFT_HOLE - HUB_D) / 2, "> 0.3"),
    ("Spline engagement in pinion (y)", HUB_Y[1] - Y_SPLINE_TIP, "> 3.5"),
    ("Spline tip to pinion front face (y)", Y_SPLINE_TIP - pg.Y_GEAR[0], "> 2 (screw)"),
]
for name, v, req in checks:
    print(f"{name:48s} {v:7.2f}  need {req}")
(OUT / "rear_plate_check.json").write_text(json.dumps(
    {"assumed_servo_MEASURE": dict(boss_h=BOSS_H, spline_l=SPLINE_L, spline_d=SPLINE_D, case_top_to_flange=H_F,
                                   ear_pattern=[49.5, 10.0]),
     "rear_plate": dict(y=[Y0, Y1], x=[-H, H], z=[PLATE_BOT, ZT], ear_band_x=[round(v, 2) for v in RW],
                        ear_band_z=[round(v, 2) for v in BAND], shaft_hole=SHAFT_HOLE,
                        holes={"gear_pins_d3": [[-9, 0], [9, 0]], "shaft": [PX, round(PZ, 2)],
                               "ears_d3.5": [[round(x, 2), round(z, 2)] for x, z in EARS]}),
     "clearances_mm": {n: round(v, 2) for n, v, _ in checks}}, indent=2))


# ---------------- sheet: rear plate check ----------------
def dim(ax, p1, p2, off, text, horiz=True, fs=7.5):
    if horiz:
        y = p1[1] + off
        ax.annotate("", (p1[0], y), (p2[0], y), arrowprops=dict(arrowstyle="<->", lw=0.7))
        ax.plot([p1[0], p1[0]], [p1[1], y], "k:", lw=0.4); ax.plot([p2[0], p2[0]], [p2[1], y], "k:", lw=0.4)
        ax.text((p1[0] + p2[0]) / 2, y + 0.4, text, ha="center", va="bottom", fontsize=fs)
    else:
        x = p1[0] + off
        ax.annotate("", (x, p1[1]), (x, p2[1]), arrowprops=dict(arrowstyle="<->", lw=0.7))
        ax.plot([p1[0], x], [p1[1], p1[1]], "k:", lw=0.4); ax.plot([p2[0], x], [p2[1], p2[1]], "k:", lw=0.4)
        ax.text(x + 0.4, (p1[1] + p2[1]) / 2, text, va="center", fontsize=fs, rotation=90)


def hole(ax, c, d, label=None):
    ax.add_patch(plt.Circle(c, d / 2, fc="white", ec="k", lw=0.8))
    ax.plot([c[0] - d * 0.8, c[0] + d * 0.8], [c[1], c[1]], "k-.", lw=0.3)
    ax.plot([c[0], c[0]], [c[1] - d * 0.8, c[1] + d * 0.8], "k-.", lw=0.3)
    if label:
        ax.text(c[0] + d / 2 + 0.5, c[1] + d / 2 + 0.2, label, fontsize=7.5)


def rect(ax, x0, z0, w, h, **kw):
    kw.setdefault("fc", "#eeeeee"); kw.setdefault("ec", "k"); kw.setdefault("lw", 0.8)
    ax.add_patch(plt.Rectangle((x0, z0), w, h, **kw))


fig = plt.figure(figsize=(16.5, 11.7))
fig.text(0.5, 0.975, "Rear plate check and revised drawing (bracket part, y = 15.5..18.5)", ha="center",
         va="top", fontsize=14, weight="bold")

ax = fig.add_axes([0.02, 0.36, 0.46, 0.58])
ax.add_patch(plt.Polygon(REAR_POLY, fc="#eeeeee", ec="k", lw=0.9))
rect(ax, -H, ZT, 40, 3, fc="#cccccc")
rect(ax, S_X0, PZ - S_W / 2, S_L, S_W, fc="none", ec="#555555", ls="--", lw=0.8)
ax.text(S_X0 + 1, PZ - S_W / 2 + 0.6, "servo case outline (behind)", fontsize=7, color="#555555")
ax.add_patch(plt.Circle(pg.G, gA_tip, fill=False, ec="#dd8452", ls=":", lw=0.8))
ax.add_patch(plt.Circle((-pg.G[0], 0), gA_tip, fill=False, ec="#dd8452", ls=":", lw=0.8))
for c in [pg.G, (-pg.G[0], 0)]:
    hole(ax, c, 3.0)
hole(ax, pg.P_pin, SHAFT_HOLE, f"dia {SHAFT_HOLE:g} (was 8)")
for e in EARS:
    hole(ax, e, 3.5)
ax.text(EARS[3][0] - 3, EARS[3][1] + 2.4, "4 x dia 3.5", fontsize=7.5)
dim(ax, (-H, PLATE_BOT), (H, PLATE_BOT), -4, "40")
dim(ax, (RW[0], BAND[1]), (RW[1], BAND[1]), 6.5, f"{RW[1]-RW[0]:.1f}")
dim(ax, (RW[0], BAND[0]), (RW[0], BAND[1]), -3, f"{BAND[1]-BAND[0]:.0f}", horiz=False)
dim(ax, (-H, BAND[0]), (-H, PLATE_BOT), -7, f"{BAND[0]-PLATE_BOT:.2f}", horiz=False)
dim(ax, (RW[1], PLATE_BOT), (RW[1], ZT), 4, f"{ZT - PLATE_BOT:.2f} to top plate", horiz=False)
dim(ax, pg.G, (-pg.G[0], 0), -6.5, "18")
dim(ax, (EARS[0][0], EARS[0][1]), (EARS[2][0], EARS[2][1]), -6, "49.5")
dim(ax, (EARS[2][0], EARS[2][1]), (EARS[3][0], EARS[3][1]), 3, "10", horiz=False)
dim(ax, (PX, PZ), (PX, 0), -3.5, f"{PZ:.2f}", horiz=False)
dim(ax, (-H, PZ), (PX, PZ), 0, "10")
ax.set_xlim(-36, 38); ax.set_ylim(-24, ZT + 9); ax.set_aspect("equal"); ax.grid(alpha=0.15)
ax.set_title("Rear plate, front view (seen from the fingers, -y)", fontsize=10)
ax.set_xlabel("x", fontsize=8); ax.set_ylabel("z", fontsize=8); ax.tick_params(labelsize=7)
ax.text(-35, -21.5, f"Holes: gear pins dia 3 H7 at (+-9, 0); shaft dia {SHAFT_HOLE:g} at ({PX:g}, {PZ:.2f}); "
        f"servo ears dia 3.5 at x = {EARS[0][0]:.2f} / {EARS[2][0]:.2f}, z = {EARS[0][1]:.2f} / {EARS[1][1]:.2f} (MEASURE)",
        fontsize=7.5)

# section through the shaft (y-z at x = -10)
ax = fig.add_axes([0.50, 0.36, 0.48, 0.58])
rect(ax, Y0, PLATE_BOT, 3, PZ - SHAFT_HOLE / 2 - PLATE_BOT, fc="#bbbbbb")
rect(ax, Y0, PZ + SHAFT_HOLE / 2, 3, ZT - PZ - SHAFT_HOLE / 2, fc="#bbbbbb")
rect(ax, pg.Y_FRONT[0], -6, 3, ZT + 6, fc="#bbbbbb")
rect(ax, -H, ZT, 40, 3, fc="#bbbbbb")
rect(ax, Y_CASE_TOP, PZ - S_W / 2, pg.Y_SERVO[1] - Y_CASE_TOP, S_W, fc="#555555", alpha=0.5)
rect(ax, Y_CASE_TOP + H_F, PZ - S_W / 2 - 0.01, 2.5, S_W, fc="#333333", alpha=0.7)
rect(ax, Y_BOSS_TOP, PZ - 4.5, BOSS_H, 9, fc="#777777")
rect(ax, Y_SPLINE_TIP, PZ - SPLINE_D / 2, SPLINE_L, SPLINE_D, fc="#999999", hatch="///")
rect(ax, pg.Y_GEAR[0], PZ - pin_tip, 8, 2 * pin_tip, fc="#c44e52", alpha=0.75)
rect(ax, NECK_Y[0], PZ - NECK_D / 2, NECK_Y[1] - NECK_Y[0], NECK_D, fc="#c44e52", alpha=0.75)
rect(ax, HUB_Y[0], PZ - HUB_D / 2, HUB_Y[1] - HUB_Y[0], HUB_D, fc="#c44e52", alpha=0.75)
rect(ax, pg.Y_GEAR[0] - 2, PZ - 2.75, 2, 5.5, fc="#444444")
ax.text(Y_CASE_TOP + 14, PZ, "MG996R case", color="w", fontsize=8, va="center")
ax.text(Y_CASE_TOP + H_F + 3, PZ + S_W / 2 + 0.8, "ear flange (bolts to standoffs)", fontsize=7)
ax.text(pg.Y_GEAR[0] + 0.3, PZ + pin_tip + 0.8, "pinion teeth", fontsize=7, color="#c44e52")
ax.text(HUB_Y[0] - 1, PZ - HUB_D / 2 - 2.6, "pinion hub dia 10", fontsize=7, color="#c44e52")
ax.text(pg.Y_GEAR[0] - 7, PZ + 4, "M3 horn screw", fontsize=7)
ax.text(Y_SPLINE_TIP - 1, PZ - 10.5, "spline (MEASURE)", fontsize=7)
dim(ax, (Y_SPLINE_TIP, PZ + 3), (Y_BOSS_TOP, PZ + 3), 6, f"{SPLINE_L:g}")
dim(ax, (Y_BOSS_TOP, PZ - 4.5), (Y_CASE_TOP, PZ - 4.5), -6.5, f"{BOSS_H:g}")
dim(ax, (Y_CASE_TOP, PZ - S_W / 2), (Y_CASE_TOP + H_F, PZ - S_W / 2), -4, f"h_f = {H_F:g} (MEASURE)")
dim(ax, (pg.Y_GEAR[0], PZ - pin_tip), (pg.Y_GEAR[1], PZ - pin_tip), -3, "8")
dim(ax, (Y0, PLATE_BOT), (Y1, PLATE_BOT), -3, "3")
ax.set_xlim(-14, 60); ax.set_ylim(-20, ZT + 8); ax.set_aspect("equal"); ax.grid(alpha=0.15)
ax.set_title(f"Section through the servo shaft (x = {PX:g}), side view", fontsize=10)
ax.set_xlabel("y", fontsize=8); ax.set_ylabel("z", fontsize=8); ax.tick_params(labelsize=7)

ax = fig.add_axes([0.02, 0.03, 0.50, 0.30]); ax.axis("off")
rows = [[n, f"{v:.2f}", req, "OK" if v > float(req.split()[-1] if req[0].isdigit() else req.split()[1]) - 1e-9 else "LOW"]
        for n, v, req in checks]
t = ax.table(cellText=rows, colLabels=["Clearance (example geometry)", "mm", "aim", ""], loc="upper center",
             cellLoc="left", colWidths=[0.6, 0.12, 0.18, 0.1])
t.auto_set_font_size(False); t.set_fontsize(8); t.scale(1, 1.25)
for (r, c), cell in t.get_celld().items():
    if r == 0:
        cell.set_facecolor("#dde5f0"); cell.set_text_props(weight="bold")
    elif c == 3:
        cell.set_facecolor("#d8f0d8" if cell.get_text().get_text() == "OK" else "#f6d0d0")
ax = fig.add_axes([0.55, 0.03, 0.43, 0.30]); ax.axis("off")
ax.text(0, 1, "Findings", fontsize=11, weight="bold", va="top")
ax.text(0, 0.9,
        "1. The dia 8 shaft hole only works if the spline reaches the pinion.\n"
        "   With the case top on the plate back face, the spline ends about\n"
        f"   {Y_SPLINE_TIP:.1f} in y - only {pg.Y_GEAR[1] - Y_SPLINE_TIP:.1f} into the 8 wide pinion. Fix: hole dia 11 and a\n"
        f"   pinion hub dia 10 inside the plate: spline engages {HUB_Y[1] - Y_SPLINE_TIP:.1f}.\n"
        "2. The servo ears are behind the case top (h_f). Bolt them to 4 M3\n"
        "   standoffs dia 5 x h_f on the plate back face (ear band, 4 x dia 3.5).\n"
        "3. Bolt the bracket to the mount block FIRST: once gear B is in, a\n"
        "   key can no longer reach the M3 screws at (+-16, 12) from below.\n"
        "4. All other edges and gaps pass (table). Measure the servo and\n"
        "   change BOSS_H, SPLINE_L, H_F and the ear pattern if they differ.",
        fontsize=9, va="top", family="monospace")
fig.text(0.985, 0.01, "mm | example values, assumptions until confirmed", ha="right", fontsize=8, color="#555555")
fig.savefig(OUT / "rear_plate_check.png", dpi=110)
plt.close(fig)


# ---------------- 3D parts ----------------
def cyl(c, d, y0, y1, color, n=20):
    return (pg.circle(c, d / 2, n), y0, y1, color)


def box(x0, x1, z0, z1, y0, y1, color):
    return ([(x0, z0), (x1, z0), (x1, z1), (x0, z1)], y0, y1, color)


st = {name: (poly, y, col) for name, poly, y, col in pg.state(th0)}
Gb, Ib = (-pg.G[0], pg.G[1]), (-pg.I[0], pg.I[1])
P1L, P2L = pg.P1(th0), pg.P2(th0)
BOX_TOP = pg.bead_z - pg.BEAD_D / 2 - pg.THREAD_LEN

PARTS = {
    "bracket": [box(-H, H, ZT, ZT + 3, -H, H, "#9fb3c8"), (pg.FRONT_POLY, *pg.Y_FRONT, "#9fb3c8"),
                (REAR_POLY, Y0, Y1, "#9fb3c8")],
    "servo": [box(S_X0, S_X0 + S_L, PZ - S_W / 2, PZ + S_W / 2, Y_CASE_TOP, pg.Y_SERVO[1], "#333333"),
              box(S_CX - EAR_SPAN / 2, S_CX + EAR_SPAN / 2, PZ - S_W / 2, PZ + S_W / 2,
                  Y_CASE_TOP + H_F, Y_CASE_TOP + H_F + 2.5, "#222222"),
              cyl(pg.P_pin, 9, Y_BOSS_TOP, Y_CASE_TOP, "#666666"),
              cyl(pg.P_pin, SPLINE_D, Y_SPLINE_TIP, Y_BOSS_TOP, "#aaaaaa")]
             + [cyl(e, 5, Y1, Y_CASE_TOP + H_F, "#c9a227", 12) for e in EARS],
    "pinion": [(st["pinion"][0], *pg.Y_GEAR, "#c44e52"), cyl(pg.P_pin, NECK_D, *NECK_Y, "#c44e52"),
               cyl(pg.P_pin, HUB_D, *HUB_Y, "#c44e52"), cyl(pg.P_pin, 5.5, pg.Y_GEAR[0] - 2, pg.Y_GEAR[0], "#444444")],
    "gear A": [(st["gear A"][0], *pg.Y_GEAR, "#dd8452"), cyl(pg.G, 8, pg.Y_CRANK[0], pg.Y_GEAR[0], "#bbaadd"),
               (st["crank A"][0], *pg.Y_CRANK, "#8172b2")],
    "gear B": [(st["gear B"][0], *pg.Y_GEAR, "#dd8452"), cyl(Gb, 8, pg.Y_CRANK[0], pg.Y_GEAR[0], "#bbaadd"),
               (st["crank B"][0], *pg.Y_CRANK, "#8172b2")],
    "gear pins": [cyl(pg.G, 3, pg.Y_FRONT[0] - 0.5, Y1 + 0.5, "#555555", 12),
                  cyl(Gb, 3, pg.Y_FRONT[0] - 0.5, Y1 + 0.5, "#555555", 12)],
    "idle links": [(st["idle A"][0], *pg.Y_IDLE, "#64b5cd"), (st["idle B"][0], *pg.Y_IDLE, "#64b5cd"),
                   cyl(pg.I, 3, pg.Y_FRONT[0] - 0.5, pg.Y_IDLE[1] + 0.5, "#555555", 12),
                   cyl(Ib, 3, pg.Y_FRONT[0] - 0.5, pg.Y_IDLE[1] + 0.5, "#555555", 12)],
    "fingers": [(st["pad A"][0], *pg.Y_PAD, "#4c72b0"), (st["pad B"][0], *pg.Y_PAD, "#4c72b0")]
               + [cyl(p, 3, pg.Y_PAD[0] - 0.5, pg.Y_CRANK[1] + 0.5, "#555555", 12) for p in (P1L, (-P1L[0], P1L[1]))]
               + [cyl(p, 3, pg.Y_IDLE[0] - 0.5, pg.Y_PAD[1] + 0.5, "#555555", 12) for p in (P2L, (-P2L[0], P2L[1]))],
}
MOUNT_BLOCK = box(-H, H, ZT + 3, ZT + 23, -H, H, "#999999")

STEPS = [
    ("1. Bracket, bolted to the 40 x 40 mount block first (4 x M3 at +-16, y = -16 / +12)", ["bracket"], (18, -55)),
    ("2. Servo: case top against the rear plate, ears on 4 standoffs dia 5 x h_f (rear view)", ["servo"], (28, 125)),
    ("3. Pinion on the spline through the dia 11 hole, hub inside the plate, M3 horn screw", ["pinion"], (14, -70)),
    ("4. Gear A + crank (left): between the plates, crank 5.98 deg from vertical, towards the centre",
     ["gear A"], (14, -70)),
    ("5. Gear B + crank (right): mesh with gear A (half a tooth offset), crank mirrored", ["gear B"], (14, -70)),
    ("6. Gear pins dia 3 x 28.5 from the front: front plate - gear hub - rear plate", ["gear pins"], (14, -40)),
    ("7. Idle links on short pins dia 3 x 7 in the front plate (y = -6.5..-3.5)", ["idle links"], (14, -40)),
    ("8. Fingers: P1 pins to the crank ends, P2 pins to the idle links, circlips", ["fingers"], (14, -40)),
]


def draw(ax, parts, new, view, title, payload=False, lims=None):
    poly, y0, y1, _ = MOUNT_BLOCK
    pg.extrude(ax, poly, y0, y1, "#999999", 0.07)
    ghosts = [n for n in parts if n not in new]
    if ghosts and not payload:
        ax.computed_zorder = False          # keep the new part in front of the see-through ghosts
    for name in ghosts:
        for poly, y0, y1, col in PARTS[name]:
            pg.extrude(ax, poly, y0, y1, "#d4d4d4", 0.18)
    for name in parts:
        if name in new:
            items = PARTS[name][::-1] if name == "servo" else PARTS[name]
            alpha = 0.25 if name == "bracket" and len(new) > 1 else 0.95
            for poly, y0, y1, col in items:
                pg.extrude(ax, poly, y0, y1, col, alpha)
    if payload:
        pg.sphere(ax, (0, 0, pg.bead_z), pg.BEAD_D / 2, "#55a868")
        ax.plot([0, 0], [0, 0], [pg.bead_z - pg.BEAD_D / 2, BOX_TOP], color="#2a7a3a", lw=1.5)
        poly, y0, y1, _ = box(-60, 60, BOX_TOP - 100, BOX_TOP, -60, 60, "#e6c27a")
        pg.extrude(ax, poly, y0, y1, "#e6c27a", 0.5)
    xl, yl, zl = lims or ((-32, 32), (-20, 60), (-40, 50))
    ax.set_xlim(*xl); ax.set_ylim(*yl); ax.set_zlim(*zl)
    ax.set_box_aspect((xl[1] - xl[0], yl[1] - yl[0], zl[1] - zl[0]))
    ax.view_init(elev=view[0], azim=view[1])
    ax.set_xlabel("x", fontsize=7); ax.set_ylabel("y", fontsize=7); ax.set_zlabel("z", fontsize=7)
    ax.tick_params(labelsize=6)
    ax.set_title(title, fontsize=9, wrap=True)


done = []
files = []
for i, (title, new, view) in enumerate(STEPS, 1):
    done += new
    fig = plt.figure(figsize=(10, 8))
    draw(fig.add_subplot(111, projection="3d"), done, new, view, title)
    fig.text(0.5, 0.02, "Coloured = added in this step, grey = already assembled. Example dimensions (mm), "
             "servo values to MEASURE.", ha="center", fontsize=8, color="#555555")
    f = OUT / f"step_{i:02d}.png"
    fig.savefig(f, dpi=110, bbox_inches="tight"); plt.close(fig); files.append(f)

fig = plt.figure(figsize=(14, 8))
draw(fig.add_subplot(121, projection="3d"), done, ["none"], (12, -40),
     "9. Bead + thread: knot the thread under the dia 8 bead, drop it between the lips (closed gap 3)",
     payload=True, lims=((-32, 32), (-20, 60), (-75, 50)))
draw(fig.add_subplot(122, projection="3d"), done, ["none"], (12, -40), "Payload: box 120 x 120 x 100, 1 kg, thread 150",
     payload=True, lims=((-70, 70), (-70, 70), (BOX_TOP - 110, 50)))
f = OUT / "step_09.png"; fig.savefig(f, dpi=110, bbox_inches="tight"); plt.close(fig); files.append(f)

fig = plt.figure(figsize=(16, 7))
for k, (th, ttl) in enumerate([(th0, "closed"), (pg.th_rel, "release"), (pg.OPEN_DEG, "open")]):
    stk = {n: p for n, p, _, _ in pg.state(th)}
    saved = {n: list(v) for n, v in PARTS.items()}
    PARTS["gear A"][0] = (stk["gear A"], *pg.Y_GEAR, "#dd8452"); PARTS["gear A"][2] = (stk["crank A"], *pg.Y_CRANK, "#8172b2")
    PARTS["gear B"][0] = (stk["gear B"], *pg.Y_GEAR, "#dd8452"); PARTS["gear B"][2] = (stk["crank B"], *pg.Y_CRANK, "#8172b2")
    PARTS["pinion"][0] = (stk["pinion"], *pg.Y_GEAR, "#c44e52")
    PARTS["idle links"][0] = (stk["idle A"], *pg.Y_IDLE, "#64b5cd"); PARTS["idle links"][1] = (stk["idle B"], *pg.Y_IDLE, "#64b5cd")
    p1, p2 = pg.P1(th), pg.P2(th)
    PARTS["fingers"] = [(stk["pad A"], *pg.Y_PAD, "#4c72b0"), (stk["pad B"], *pg.Y_PAD, "#4c72b0")] \
        + [cyl(p, 3, pg.Y_PAD[0] - 0.5, pg.Y_CRANK[1] + 0.5, "#555555", 12) for p in (p1, (-p1[0], p1[1]))] \
        + [cyl(p, 3, pg.Y_IDLE[0] - 0.5, pg.Y_PAD[1] + 0.5, "#555555", 12) for p in (p2, (-p2[0], p2[1]))]
    draw(fig.add_subplot(1, 3, k + 1, projection="3d"), done, done, (14, -40), f"10. Function check: {ttl}")
    PARTS.update(saved)
f = OUT / "step_10.png"; fig.savefig(f, dpi=110, bbox_inches="tight"); plt.close(fig); files.append(f)

# overview grid of steps 1-8
fig, axs = plt.subplots(2, 4, figsize=(20, 10.5))
for ax, f in zip(axs.flat, files[:8]):
    ax.imshow(plt.imread(f)); ax.axis("off")
fig.suptitle("Assembly sequence, steps 1-8 (coloured = new part)", fontsize=14)
fig.tight_layout()
fig.savefig(OUT / "assembly_overview.png", dpi=100); plt.close(fig)
print("saved", OUT)
