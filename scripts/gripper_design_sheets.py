# Purpose: multi-page design sheet (PDF + PNG per page) for the pinion-driven parallelogram
#          gripper on the 40 x 40 mount: overview, BOM, assembly coordinates, part drawings,
#          pins, Motion Design joint table and hand calculation.
# Values are example assumptions (mm) from parallelogram_gripper.py and gear_detail_sheets.py.
import json
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.image as mpimg
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import parallelogram_gripper as pg  # noqa: E402  (regenerates its own images)

OUT = HERE.parent / "cad" / "design_sheets"
OUT.mkdir(parents=True, exist_ok=True)
CONCEPT = HERE.parent / "cad" / "concept"
gd = json.loads((HERE / "gear_detail.json").read_text())
GA, GP = gd["gear_A_B"], gd["pinion"]

A3 = (16.5, 11.7)
pages = []
H = pg.MOUNT / 2
ZT = pg.Z_TOP                          # underside of the top plate
th0, thr, tho = pg.th0, pg.th_rel, pg.OPEN_DEG
P1c, P2c = pg.P1(th0), pg.P2(th0)


def new_page(title, num):
    fig = plt.figure(figsize=A3)
    fig.text(0.5, 0.975, title, ha="center", va="top", fontsize=14, weight="bold")
    fig.text(0.985, 0.012, f"Sheet {num}  |  Parallelogram payload gripper, 40 x 40 mount  |  mm  |  "
             "example values, assumptions until confirmed", ha="right", fontsize=8, color="#555555")
    pages.append((fig, f"sheet_{num:02d}"))
    return fig


def dim(ax, p1, p2, off, text, horiz=True, fs=7.5):
    if horiz:
        y = p1[1] + off
        ax.annotate("", (p1[0], y), (p2[0], y), arrowprops=dict(arrowstyle="<->", lw=0.7))
        ax.plot([p1[0], p1[0]], [p1[1], y], "k:", lw=0.4); ax.plot([p2[0], p2[0]], [p2[1], y], "k:", lw=0.4)
        ax.text((p1[0] + p2[0]) / 2, y + 0.5, text, ha="center", va="bottom", fontsize=fs)
    else:
        x = p1[0] + off
        ax.annotate("", (x, p1[1]), (x, p2[1]), arrowprops=dict(arrowstyle="<->", lw=0.7))
        ax.plot([p1[0], x], [p1[1], p1[1]], "k:", lw=0.4); ax.plot([p2[0], x], [p2[1], p2[1]], "k:", lw=0.4)
        ax.text(x + 0.5, (p1[1] + p2[1]) / 2, text, va="center", fontsize=fs, rotation=90)


def hole(ax, c, d, label=None, fs=7):
    ax.add_patch(plt.Circle(c, d / 2, fc="white", ec="k", lw=0.7))
    ax.plot([c[0] - d * 0.8, c[0] + d * 0.8], [c[1], c[1]], "k-.", lw=0.3)
    ax.plot([c[0], c[0]], [c[1] - d * 0.8, c[1] + d * 0.8], "k-.", lw=0.3)
    if label:
        ax.text(c[0] + d / 2 + 0.6, c[1] + d / 2 + 0.3, label, fontsize=fs)


def rect(ax, x0, y0, w, h, **kw):
    kw.setdefault("fc", "#eeeeee"); kw.setdefault("ec", "k"); kw.setdefault("lw", 0.8)
    ax.add_patch(plt.Rectangle((x0, y0), w, h, **kw))


def table(ax, rows, header, widths=None, fs=8, scale=1.35):
    ax.axis("off")
    t = ax.table(cellText=rows, colLabels=header, loc="upper center", cellLoc="left", colWidths=widths)
    t.auto_set_font_size(False); t.set_fontsize(fs); t.scale(1, scale)
    for (r, c), cell in t.get_celld().items():
        if r == 0:
            cell.set_facecolor("#dde5f0"); cell.set_text_props(weight="bold")
    return t


def show_img(ax, name):
    ax.imshow(mpimg.imread(CONCEPT / name)); ax.axis("off")


def setup(ax, xl, yl, title, xlabel="x", ylabel="z"):
    ax.set_xlim(*xl); ax.set_ylim(*yl); ax.set_aspect("equal"); ax.grid(alpha=0.15)
    ax.set_title(title, fontsize=10); ax.set_xlabel(xlabel, fontsize=8); ax.set_ylabel(ylabel, fontsize=8)
    ax.tick_params(labelsize=7)


# ---------------- servo ear holes (verify on the actual servo) ----------------
SERVO_CX = pg.P_pin[0] - pg.SERVO["shaft_from_end"] + pg.SERVO["L"] / 2
EAR_DX, EAR_DZ = 49.5 / 2, 10.0 / 2
EARS = [(SERVO_CX + sx * EAR_DX, pg.P_pin[1] + sz * EAR_DZ) for sx in (-1, 1) for sz in (-1, 1)]
REAR_W = (SERVO_CX - EAR_DX - 4, SERVO_CX + EAR_DX + 4)        # widened band for the ears
REAR_BAND = (pg.P_pin[1] - 9, pg.P_pin[1] + 9)
TOP_HOLES = [(sx * 16, y) for sx in (-1, 1) for y in (-16, 12)]

# ---------------- sheet 1: overview ----------------
fig = new_page("Parallelogram payload gripper - assembly overview", 1)
show_img(fig.add_axes([0.01, 0.40, 0.66, 0.55]), "gripper_3d.png")
ax = fig.add_axes([0.68, 0.40, 0.31, 0.55])
spec = [["Mount", "40 x 40 block, bracket bolted by 4 x M3"],
        ["Drive", "MG996R servo -> pinion m0.75 z12 (x +0.3)"],
        ["Gears", "2 x m0.75 z24, pivots 18 apart, ratio 2:1"],
        ["Linkage", "parallelogram per side, links 24"],
        ["Payload", "1 kg box on a 1.5 thread with an 8 bead"],
        ["Hold", "bead on fingertip lips, gap 3"],
        ["Release", f"servo {pg.calc['release_servo_travel_deg']:.1f} deg (lip gap 9)"],
        ["Full open", f"servo {pg.calc['full_servo_travel_deg']:.0f} deg (lip gap {pg.calc['lip_gap_open_mm']:.1f})"],
        ["Hold torque", f"{pg.calc['hold_torque_servo_1g_Nm']:.3f} N m at 1 g, "
                        f"{pg.calc['hold_torque_servo_LF2_Nm']:.3f} at x2"],
        ["Depth", f"about {pg.calc['gripper_depth_below_adapter_mm']:.0f} below the mount"],
        ["Footprint", "40 x 40 closed; servo ears 57 wide at the rear"]]
table(ax, spec, ["Item", "Value"], [0.28, 0.72], fs=9, scale=1.7)
ax = fig.add_axes([0.03, 0.04, 0.45, 0.33]); ax.axis("off")
ax.text(0, 1, "Coordinate system used on every sheet", fontsize=11, weight="bold", va="top")
ax.text(0, 0.86, "Origin: midpoint between the two gear pivots.\n"
        "x: sideways (left finger at -x), z: up, y: along the pins (towards the servo = +y).\n"
        "Mount centre line / drone CG line: x = 0, y = 0 (bead and thread hang on it).\n"
        f"Underside of the bracket top plate: z = {ZT:.2f}  (top face z = {ZT + 3:.2f} touches the mount).\n\n"
        "Layers along y (front to back):\n"
        f"  front plate {pg.Y_FRONT}   idle links {pg.Y_IDLE}   fingers {pg.Y_PAD}\n"
        f"  cranks {pg.Y_CRANK}   gears + pinion {pg.Y_GEAR}   rear plate {pg.Y_PLATE}\n"
        f"  servo body {pg.Y_SERVO[0]:.1f} to {pg.Y_SERVO[1]:.1f}", fontsize=9, va="top", family="monospace")
ax = fig.add_axes([0.52, 0.04, 0.46, 0.33]); ax.axis("off")
ax.text(0, 1, "Sheet index", fontsize=11, weight="bold", va="top")
ax.text(0, 0.86, "1  Assembly overview\n2  Bill of materials and assembly positions\n3  Bracket (one piece)\n"
        "4  Gear A + crank, gear B + crank\n5  Servo pinion (your driving gear) - check sheet\n6  Fingers\n"
        "7  Idle links, pins, bead and thread\n8  Motion Design joints, driver and outputs\n9  Hand calculation and curves",
        fontsize=9.5, va="top", family="monospace")

# ---------------- sheet 2: BOM + positions ----------------
fig = new_page("Bill of materials and assembly positions", 2)
bom = [["1", "Bracket (top + rear + front plate)", "1", "Al 6061 or PETG/CF print", "Sheet 3"],
       ["2", "Servo MG996R + 4 M3 standoffs dia 5 x h_f", "1", "bought", "ears on standoffs, rear plate"],
       ["3", "Servo pinion m0.75 z12 x+0.3", "1", "steel / brass", "Sheet 5 (your part)"],
       ["4", "Gear A + crank (left)", "1", "Al 7075 / brass", "Sheet 4"],
       ["5", "Gear B + crank (right)", "1", "Al 7075 / brass", "Sheet 4 (mirror crank)"],
       ["6", "Idle link", "2", "Al 6061, 3 thick", "Sheet 7"],
       ["7", "Finger left / right", "1 + 1", "Al 6061, 6 thick", "Sheet 6 (mirror pair)"],
       ["8", "Pin dia 3 x 28.5 (gear pivots)", "2", "steel dowel", "Sheet 7"],
       ["9", "Pin dia 3 x 7 (idle pivots, front plate)", "2", "steel dowel", "Sheet 7"],
       ["10", "Pin dia 3 x 11 (P1 crank-finger)", "2", "steel, 2 e-clips each", "Sheet 7"],
       ["11", "Pin dia 3 x 11 (P2 idle-finger)", "2", "steel, 2 e-clips each", "Sheet 7"],
       ["12", "M3 x 8 screws (bracket to mount)", "4", "steel", "pattern 32 x 28"],
       ["13", "Bead dia 8 + thread dia 1.5 x 150", "1", "steel/POM bead, braided line", "Sheet 7"],
       ["14", "Payload box 120 x 120 x 100, 1 kg", "1", "-", "thread at the box top centre"]]
table(fig.add_axes([0.02, 0.50, 0.96, 0.43]), bom, ["#", "Part", "Qty", "Material", "Drawing"],
      [0.04, 0.36, 0.07, 0.25, 0.28], fs=9, scale=1.45)
pos = [["Gear A pivot G_A", "(-9, 0)", "gear B pivot G_B", "(9, 0)"],
       ["Idle pivot I_A", "(-17, 8)", "idle pivot I_B", "(17, 8)"],
       ["Pinion centre", f"({pg.P_pin[0]:.0f}, {pg.P_pin[1]:.2f})", "servo body centre", f"({SERVO_CX:.2f}, {pg.P_pin[1]:.2f})"],
       ["P1 left, closed", f"({P1c[0]:.2f}, {P1c[1]:.2f})", "P1 right, closed", f"({-P1c[0]:.2f}, {P1c[1]:.2f})"],
       ["P2 left, closed", f"({P2c[0]:.2f}, {P2c[1]:.2f})", "P2 right, closed", f"({-P2c[0]:.2f}, {P2c[1]:.2f})"],
       ["Crank angle closed", f"{th0:.2f} deg from vertical", "bead centre", f"(0, {pg.bead_z:.2f})"],
       ["Crank angle at release", f"{thr:.2f} deg", "crank angle open", f"{tho:.0f} deg"]]
table(fig.add_axes([0.02, 0.06, 0.55, 0.38]), pos, ["Point (front view, x, z)", "Value", "Point", "Value"],
      [0.25, 0.27, 0.22, 0.26], fs=9, scale=1.6)
ax = fig.add_axes([0.60, 0.04, 0.38, 0.42]); ax.axis("off")
ax.text(0, 1, "Assembling in CATIA (closed position)", fontsize=11, weight="bold", va="top")
ax.text(0, 0.9, "1. Insert the bracket; it is fixed (mount block above it).\n"
        "2. Gear A + crank: axis on G_A, gear face on y = 7..15,\n   crank pointing to P1 left (5.98 deg from vertical).\n"
        "3. Gear B + crank: same at G_B, crank to P1 right.\n"
        "4. Rotate each gear about its pin until the teeth mesh\n   (gear B half a tooth = 7.5 deg off gear A).\n"
        "5. Pinion on the servo shaft at the pinion centre; turn it\n   until a gap faces gear A.\n"
        "6. Idle links from I_A / I_B to P2 (y = -6.5..-3.5).\n"
        "7. Fingers: P1 pin to the crank end, P2 pin to the idle link\n   end, finger plate on y = -3..3.\n"
        "8. Bead centre at (0, 0, bead z), thread straight down.\n\n"
        "Use one Physical Product per part so Motion Design can\nassign a body to each (bracket, pinion, gear A, gear B,\n"
        "idle A, idle B, finger L, finger R, bead, thread, box).", fontsize=9, va="top", family="monospace")

# ---------------- sheet 3: bracket ----------------
fig = new_page("Part 1 - Bracket (one piece: top plate + rear plate + front plate)", 3)
ax = fig.add_axes([0.02, 0.42, 0.32, 0.52])
rect(ax, -H, -14, 40, ZT + 14)
rect(ax, REAR_W[0], REAR_BAND[0], REAR_W[1] - REAR_W[0], REAR_BAND[1] - REAR_BAND[0])
rect(ax, -H, ZT, 40, 3, fc="#cccccc")
for c in [pg.G, (-pg.G[0], 0)]:
    hole(ax, c, 3.0)
hole(ax, pg.P_pin, 11.0, "dia 11")
for e in EARS:
    hole(ax, e, 3.5)
dim(ax, (-H, -14), (H, -14), -4, "40")
dim(ax, (REAR_W[0], REAR_BAND[1]), (REAR_W[1], REAR_BAND[1]), 3, f"{REAR_W[1]-REAR_W[0]:.1f}")
dim(ax, (H, -14), (H, ZT + 3), 9, f"{ZT + 17:.2f}", horiz=False)
dim(ax, pg.G, (-pg.G[0], 0), -5, "18")
dim(ax, (-H, -14), (-H, 0), -5, "14", horiz=False)
dim(ax, (-H, 0), (-H, pg.P_pin[1]), -10, f"{pg.P_pin[1]:.2f}", horiz=False)
dim(ax, (EARS[0][0], EARS[0][1]), (EARS[2][0], EARS[2][1]), -8, "49.5 (ear holes)")
dim(ax, (EARS[2][0], EARS[2][1]), (EARS[3][0], EARS[3][1]), 4, "10", horiz=False)
ax.text(-H, -24, "Rear plate, viewed from the front (y = 15.5..18.5).\nGear pin holes dia 3 at (+-9, 0); servo shaft dia 11 at "
        f"({pg.P_pin[0]:.0f}, {pg.P_pin[1]:.2f}).\nServo ear holes dia 3.5: 49.5 x 10 about the servo body centre -\n"
        "VERIFY against your servo before drilling.", fontsize=7.5)
setup(ax, (-36, 36), (-30, ZT + 9), "Rear plate (front view)")

ax = fig.add_axes([0.35, 0.42, 0.30, 0.52])
ax.add_patch(plt.Polygon(pg.FRONT_POLY, fc="#eeeeee", ec="k", lw=0.8))
rect(ax, -H, ZT, 40, 3, fc="#cccccc")
for c in [pg.G, (-pg.G[0], 0), pg.I, (-pg.I[0], pg.I[1])]:
    hole(ax, c, 3.0)
dim(ax, (-H, -6), (H, -6), -4, "40")
dim(ax, pg.I, (-pg.I[0], pg.I[1]), 4, "34 (idle pins)")
dim(ax, pg.G, (-pg.G[0], 0), -4, "18 (gear pins)")
dim(ax, (H, -6), (H, ZT), 4, f"{ZT + 6:.2f}", horiz=False)
dim(ax, (-H, 0), (-H, pg.I[1]), -4, "8", horiz=False)
dim(ax, (-H, -6), (-H, 0), -4, "6", horiz=False)
ax.text(-H, -17, "Front plate (y = -10..-7), 3 thick.\nHoles dia 3: gear pins (+-9, 0), idle pins (+-17, 8).\n"
        "Lower edge at z = -6 so the fingers pass below it.", fontsize=7.5)
setup(ax, (-30, 30), (-22, ZT + 9), "Front plate (front view)")

ax = fig.add_axes([0.66, 0.42, 0.33, 0.52])
rect(ax, -H, -H, 40, 40, fc="#dddddd")
for c in TOP_HOLES:
    hole(ax, c, 3.4)
rect(ax, -H, pg.Y_FRONT[0], 40, 3, fc="#aaaaaa")
rect(ax, -H, pg.Y_PLATE[0], 40, 3, fc="#aaaaaa")
dim(ax, (-H, -H), (H, -H), -4, "40")
dim(ax, (H, -H), (H, H), 4, "40", horiz=False)
dim(ax, TOP_HOLES[0], TOP_HOLES[2], -6, "32")
dim(ax, (TOP_HOLES[2][0], -16), (TOP_HOLES[2][0], 12), 9, "28", horiz=False)
dim(ax, (-H, 0), (-H, pg.Y_FRONT[0]), -4, "10", horiz=False)
dim(ax, (-H, 0), (-H, pg.Y_PLATE[0]), -8, "15.5", horiz=False)
ax.text(-H, -28, "Top plate 40 x 40 x 3 (view from above, y up the page).\n4 x M3 clearance dia 3.4 at x = +-16, "
        "y = -16 and +12\n(drill the mount block to match). Grey bands: where the\nfront and rear plates join (3 thick each).",
        fontsize=7.5)
setup(ax, (-30, 30), (-32, 26), "Top plate (top view)", "x", "y")

ax = fig.add_axes([0.02, 0.04, 0.45, 0.34])
rect(ax, -H, ZT, 40, 3, fc="#cccccc")
rect(ax, pg.Y_FRONT[0], -6, 3, ZT + 6)
rect(ax, pg.Y_PLATE[0], -14, 3, ZT + 14)
rect(ax, pg.Y_SERVO[0], pg.P_pin[1] - 9.85, pg.Y_SERVO[1] - pg.Y_SERVO[0], 19.7, fc="#777777", alpha=0.4)
ax.text(pg.Y_SERVO[0] + 2, pg.P_pin[1], "servo (ref)", fontsize=7, va="center")
dim(ax, (pg.Y_FRONT[0], ZT + 3), (pg.Y_PLATE[1], ZT + 3), 3, f"{pg.Y_PLATE[1]-pg.Y_FRONT[0]:.1f} between outer faces")
dim(ax, (pg.Y_FRONT[1], -6), (pg.Y_PLATE[0], -6), -5, f"{pg.Y_PLATE[0]-pg.Y_FRONT[1]:.1f} inside")
ax.text(-H, -24, "Side view (x into the page). Top plate -20..20 in y; front plate at y -10..-7, rear plate at 15.5..18.5.",
        fontsize=7.5)
setup(ax, (-24, 60), (-28, ZT + 10), "Bracket side view", "y", "z")
ax = fig.add_axes([0.52, 0.04, 0.46, 0.34]); ax.axis("off")
ax.text(0, 1, "Notes", fontsize=11, weight="bold", va="top")
ax.text(0, 0.88, "- Model as one part: Pad the top plate, then Pad the two hanging plates.\n"
        "- Inside corner fillets R2 where the plates meet the top.\n"
        "- All pin holes dia 3 H7 (pins are a press fit in the bracket,\n  the moving parts turn on them).\n"
        "- The idle pins are held only by the front plate: the gear teeth\n"
        "  pass 0.06 from where a long idle pin would be.\n"
        "- In Motion Design this whole part + the frame is the fixed body.", fontsize=9, va="top", family="monospace")

# ---------------- sheet 4: gear + crank ----------------
fig = new_page("Parts 4 and 5 - Gear A + crank (left) and gear B + crank (right)", 4)
import gear_detail_sheets as gds  # noqa: E402
gA = gds.gear_data(24, 0.0)
ax = fig.add_axes([0.02, 0.40, 0.40, 0.52])
ax.add_patch(plt.Polygon(gds.outline(gA), fc="#f3c9a8", ec="k", lw=0.5))
ang = math.radians(-90 + th0)
end = (24 * math.cos(ang), 24 * math.sin(ang))
ax.add_patch(plt.Polygon(pg.link_poly((0, 0), end, 5), fc="#8172b2", ec="k", alpha=0.6))
ax.add_patch(plt.Circle((0, 0), 4, fc="#bbaadd", ec="k"))
hole(ax, (0, 0), 3.0, "bore dia 3")
hole(ax, end, 3.0, "P1 hole dia 3")
dim(ax, (0, 0), (0, -24), -12, "24 (to P1)", horiz=False)
ax.plot([0, 0], [0, -26], "k-.", lw=0.4)
ax.text(1.0, -9, f"{th0:.2f} deg", fontsize=8)
for key, col in [("da", "r"), ("d", "b"), ("df", "m")]:
    ax.add_patch(plt.Circle((0, 0), gA[key] / 2, fill=False, ec=col, ls="--", lw=0.6))
ax.text(10.5, 8, f"outside dia {gA['da']:.2f}\npitch dia {gA['d']:.2f}\nroot dia {gA['df']:.3f}", fontsize=8)
setup(ax, (-16, 22), (-30, 14), "Gear A + crank, front view (closed, crank towards the centre)")
ax = fig.add_axes([0.43, 0.40, 0.25, 0.52])
rect(ax, pg.Y_GEAR[0], -gA["da"] / 2, 8, gA["da"], fc="#f3c9a8")
rect(ax, pg.Y_CRANK[0], -26.5, 3, 30, fc="#8172b2", alpha=0.6)
rect(ax, pg.Y_CRANK[0], -4, pg.Y_GEAR[1] - pg.Y_CRANK[0], 8, fc="#bbaadd", alpha=0.7)
ax.plot([pg.Y_CRANK[0] - 2, pg.Y_GEAR[1] + 2], [0, 0], "k-.", lw=0.5)
dim(ax, (pg.Y_CRANK[0], -gA["da"] / 2), (pg.Y_GEAR[1], -gA["da"] / 2), -4, f"{pg.Y_GEAR[1]-pg.Y_CRANK[0]:.1f}")
dim(ax, (pg.Y_GEAR[0], gA["da"] / 2), (pg.Y_GEAR[1], gA["da"] / 2), 2, "8 (gear)")
dim(ax, (pg.Y_CRANK[0], 3.5), (pg.Y_CRANK[1], 3.5), 6, "3 (crank)")
ax.text(pg.Y_CRANK[0] - 1, -29, "hub dia 8 joins crank and gear;\n0.5 gap between crank and gear face", fontsize=7.5)
setup(ax, (0, 20), (-32, 18), "Side view (y)", "y", "z")
gear_rows = [["Module / teeth / shift", "0.75 / 24 / 0"], ["Pitch / base dia", f"{gA['d']:.3f} / {gA['db']:.3f}"],
             ["Outside / root dia", f"{gA['da']:.3f} / {gA['df']:.3f}"], ["Tooth thickness (pitch)", f"{gA['s']:.3f}"],
             ["Face width", "8 (y = 7..15)"], ["Crank", "24 centres, 5 wide, 3 thick, R2.5 ends"],
             ["Crank layer", "y = 3.5..6.5"], ["Hub", "dia 8, y = 3.5..15"], ["Bore", "dia 3, running fit on the pin"],
             ["Flank points", "sheet gear_A_detail.png"]]
table(fig.add_axes([0.70, 0.45, 0.29, 0.48]), gear_rows, ["Gear A / B", "Value"], [0.5, 0.5], fs=8.5, scale=1.6)
ax = fig.add_axes([0.02, 0.04, 0.96, 0.32]); ax.axis("off")
ax.text(0, 1, "Building it and the right-hand version", fontsize=11, weight="bold", va="top")
ax.text(0, 0.86, "1. Gear: as in gear_catia_steps.png (parameters, one involute tooth, pad 8, circular pattern 24).\n"
        "2. Hub: Pad a dia 8 circle from the gear back face 3.5 + 0.5 towards -y (to y = 3.5).\n"
        "3. Crank: sketch on the y = 3.5 face: slot 5 wide from the bore centre to a point 24 away; Pad 3.\n"
        "   Left gear (A): crank 5.98 deg from straight down, towards +x (the centre). Right gear (B): mirror, towards -x.\n"
        "4. Bore dia 3 through hub and gear; hole dia 3 at the crank end (P1).\n"
        "5. Tooth phase: build both gears the same, then rotate them in the assembly until the teeth mesh (B is half a tooth\n"
        "   off A). For Motion Design with a Gear joint the phase does not change the result.",
        fontsize=9.5, va="top", family="monospace")

# ---------------- sheet 5: pinion check ----------------
fig = new_page("Part 3 - Servo pinion (your driving gear): check values", 5)
show_img(fig.add_axes([0.01, 0.30, 0.98, 0.64]), "gear_pinion_detail.png")
rows = [["Module / teeth / shift", "0.75 / 12 / +0.3"], ["Outside dia", f"{GP['da']:.3f}"], ["Root dia", f"{GP['df']:.3f}"],
        ["Pitch dia", f"{GP['d']:.3f}"], ["Tooth thickness (pitch)", f"{GP['s']:.3f}"],
        ["Centre distance to gear A", f"{gd['pinion_A_working_centre_mm']:.3f}"],
        ["Pinion centre in the assembly", f"({gd['pinion_centre_mm'][0]:.0f}, {gd['pinion_centre_mm'][1]:.2f})"],
        ["Face width / layer", "8 / y = 7..15"], ["Hub (behind the teeth)", "neck dia 7 y 15..15.5, hub dia 10 y 15.5..16.8"],
        ["Bore", "spline bore from the hub end, M3 screw hole to the front (measure spline)"]]
table(fig.add_axes([0.05, 0.04, 0.55, 0.24]), rows, ["Check on your model", "Value"], [0.5, 0.5], fs=9, scale=1.4)
fig.text(0.63, 0.22, "If you built the pinion without the +0.3 shift (outside dia 10.5),\n"
         "move its centre to 13.5 from gear A instead: (-10, 13.46).\nEither works in the simulation; the shift "
         "avoids undercut\nif the gears are made.", fontsize=10, va="top")

# ---------------- sheet 6: fingers ----------------
fig = new_page("Part 7 - Fingers (left shown, right = mirror)", 6)
ax = fig.add_axes([0.02, 0.06, 0.50, 0.88])
ax.add_patch(plt.Polygon(pg.PAD, fc="#c6d4ea", ec="k", lw=1))
hole(ax, (0, 0), 3.0, "P1 dia 3")
hole(ax, pg.DGI, 3.0, "P2 dia 3")
for i, (x, z) in enumerate(pg.PAD):
    ax.plot(x, z, "ko", ms=3)
    ax.text(x + 0.3, z + 0.35, f"{chr(65+i)} ({x:g}, {z:g})", fontsize=8)
bead_rel = (-P1c[0], pg.bead_z - P1c[1])
ax.add_patch(plt.Circle(bead_rel, pg.BEAD_D / 2, fill=False, ec="#55a868", ls="--"))
ax.text(bead_rel[0] - 3, bead_rel[1] + 4.5, "bead (ref)", color="#2a7a3a", fontsize=8)
ax.plot([bead_rel[0], bead_rel[0]], [bead_rel[1], -24], color="#2a7a3a", lw=0.8, ls="--")
ax.text(bead_rel[0] + 0.3, -23.5, "centre line (x = 0)", fontsize=7, color="#2a7a3a")
dim(ax, (0, 0), pg.DGI, 2.5, "11.31 at 135 deg", horiz=True)
dim(ax, (pg.LIP_IN, pg.LIP_TOP), (pg.LIP_IN, pg.LIP_BOT), 2.0, f"{pg.LIP_TOP - pg.LIP_BOT:.1f}", horiz=False)
dim(ax, (-3, pg.LIP_BOT), (pg.LIP_IN, pg.LIP_BOT), -2.5, "8")
dim(ax, (pg.BODY_IN, pg.LIP_TOP), (bead_rel[0], pg.LIP_TOP), 1.2, f"{bead_rel[0]-pg.BODY_IN:.1f} to centre")
dim(ax, (-3, 0), (-3, pg.LIP_BOT), -9, f"{-pg.LIP_BOT:.1f}", horiz=False)
setup(ax, (-14, 12), (-27, 14), "Left finger profile, origin at P1, +x towards the centre line")
rows = [["Thickness", "6 (y = -3..3)"], ["Pins", "P1 (0, 0) to crank, P2 (-8, 8) to idle link, dia 3"],
        ["Lip", f"inner face x = {pg.LIP_IN:g}, corner z = {pg.LIP_TOP:g}, bottom {pg.LIP_BOT:g}"],
        ["Pocket floor", f"from (1, {pg.LIP_TOP + 0.8:g}) down to the lip corner (5, {pg.LIP_TOP:g})"],
        ["Pocket wall", f"x = {pg.BODY_IN:g} (clears the bead by 1.5 when closed)"],
        ["Closed lip gap", "3 (lips at x = +-1.5 in the assembly)"],
        ["Bead contact", f"lip edges, {pg.calc['bead_contact_angle_deg']} deg from vertical"],
        ["Edges", "break the lip edges R0.3; corners R1 elsewhere"],
        ["Right finger", "mirror about the x = 0 plane"]]
table(fig.add_axes([0.55, 0.50, 0.43, 0.42]), rows, ["Finger", "Value"], [0.25, 0.75], fs=9, scale=1.7)
ax = fig.add_axes([0.55, 0.06, 0.43, 0.40]); ax.axis("off")
ax.text(0, 1, "How to model", fontsize=11, weight="bold", va="top")
ax.text(0, 0.88, "1. Sketch on the y = 0 plane with the origin at P1.\n"
        "2. Polyline through points A..J (table on the left).\n"
        "3. Holes dia 3 at P1 (0, 0) and P2 (-8, 8).\n"
        "4. Pad 3 each side of the sketch plane (6 total).\n"
        "5. Mirror the body about x = 0 for the right finger\n   (or a separate mirrored part).\n"
        f"6. Assembly: P1 at ({P1c[0]:.2f}, {P1c[1]:.2f}), P2 at\n   ({P2c[0]:.2f}, {P2c[1]:.2f}) - the finger stays\n"
        "   upright (no rotation) in every position.", fontsize=9.5, va="top", family="monospace")

# ---------------- sheet 7: idle link, pins, bead ----------------
fig = new_page("Part 6 idle link, pins, bead and thread", 7)
ax = fig.add_axes([0.02, 0.45, 0.30, 0.48])
ax.add_patch(plt.Polygon(pg.link_poly((0, 0), (0, -24), 5), fc="#cfe8ef", ec="k"))
hole(ax, (0, 0), 3.0, "dia 3")
hole(ax, (0, -24), 3.0, "dia 3")
dim(ax, (0, 0), (0, -24), 6, "24", horiz=False)
dim(ax, (-2.5, -26.5), (2.5, -26.5), -3, "5")
ax.text(-9, -34, "Idle link x 2, 3 thick, R2.5 ends.\nLayer y = -6.5..-3.5.\nI end at (+-17, 8), P2 end on the finger.",
        fontsize=8)
setup(ax, (-12, 12), (-36, 5), "Idle link")
pins = [["Gear pivot", "2", "dia 3 x 28.5", "y -10 to 18.5", "front plate - gear hub - rear plate"],
        ["Idle pivot", "2", "dia 3 x 7", "y -10 to -3", "front plate - idle link (short: gear clearance)"],
        ["P1", "2", "dia 3 x 11", "y -3 to 6.5", "finger - crank, e-clip grooves 9.5 apart"],
        ["P2", "2", "dia 3 x 11", "y -6.5 to 3", "idle link - finger, e-clip grooves 9.5 apart"]]
table(fig.add_axes([0.35, 0.62, 0.63, 0.30]), pins, ["Pin", "Qty", "Size", "Span", "Through"],
      [0.12, 0.06, 0.14, 0.18, 0.50], fs=9, scale=1.7)
ax = fig.add_axes([0.35, 0.06, 0.30, 0.52])
ax.add_patch(plt.Circle((0, 0), 4, fc="#55a868", ec="k"))
rect(ax, -0.75, -40, 1.5, 36, fc="#2a7a3a")
hole(ax, (0, 0), 1.8)
dim(ax, (-4, 0), (4, 0), 6, "dia 8")
dim(ax, (0.75, -4), (0.75, -40), 5, "150 to the box (shortened)", horiz=False)
ax.text(-9, -45, "Bead: dia 8 sphere, dia 1.8 through hole,\nthread knotted under it.\n"
        "Thread: dia 1.5 braided line, 150 long,\nends at the box top centre.", fontsize=8)
setup(ax, (-12, 14), (-50, 8), "Bead and thread")
ax = fig.add_axes([0.68, 0.06, 0.30, 0.52]); ax.axis("off")
ax.text(0, 1, "Clearance checks (example geometry)", fontsize=11, weight="bold", va="top")
ax.text(0, 0.9, f"- Links never line up with the ground link:\n  margin {pg.calc['singularity_margin_deg']} deg.\n"
        "- Bead to gear teeth: fingers hold it\n  well below the gears.\n"
        "- Finger top to gear pins: > 13 when closed.\n"
        "- Idle link to gear pin: > 7.\n"
        "- Idle pin to gear tip circle: 0.06 -> short\n  idle pins on the front plate only.\n"
        f"- Fingers rise {pg.calc['pad_vertical_travel_mm']} over the full opening.\n"
        f"- Open width: P2 at x = +-{-pg.P2(tho)[0]:.1f}.", fontsize=9.5, va="top", family="monospace")

# ---------------- sheet 8: Motion Design ----------------
fig = new_page("Motion Design model - bodies, joints, driver, outputs", 8)
joints = [["Fix", "bracket + frame", "ground", "6", ""],
          ["Revolute (driven)", "pinion", "bracket", "5", f"axis y at ({pg.P_pin[0]:.0f}, {pg.P_pin[1]:.2f})"],
          ["Revolute", "gear A + crank", "bracket", "5", "axis y at (-9, 0)"],
          ["Revolute", "gear B + crank", "bracket", "5", "axis y at (9, 0)"],
          ["Revolute", "idle A", "bracket", "5", "axis y at (-17, 8)"],
          ["Revolute", "idle B", "bracket", "5", "axis y at (17, 8)"],
          ["Spherical", "finger L", "crank A", "3", "at P1 left"],
          ["Universal", "finger L", "idle A", "4", "at P2 left: pin axis + axis normal to link and pin"],
          ["Spherical", "finger R", "crank B", "3", "at P1 right"],
          ["Universal", "finger R", "idle B", "4", "at P2 right"],
          ["Gear", "pinion", "gear A", "1", "ratio 2 (12:24), opposite rotation"],
          ["Gear", "gear A", "gear B", "1", "ratio 1, opposite rotation"],
          ["Contact", "bead", "finger L / R lips", "-", "friction 0.2 (assumption)"],
          ["Spherical", "thread rod", "bead", "3", "rod 150, light"],
          ["Universal", "box", "thread rod", "4", "at the box top centre"]]
table(fig.add_axes([0.02, 0.42, 0.62, 0.52]), joints, ["Joint", "Body 1", "Body 2", "Removes", "Where"],
      [0.15, 0.15, 0.15, 0.08, 0.47], fs=8.5, scale=1.45)
ax = fig.add_axes([0.66, 0.42, 0.33, 0.52]); ax.axis("off")
ax.text(0, 1, "Degree-of-freedom count (mechanism)", fontsize=11, weight="bold", va="top")
ax.text(0, 0.9, "Moving bodies: pinion, gear A, gear B, idle A,\nidle B, finger L, finger R = 7 -> 42\n"
        "Removed: 5 + 4 x 5 + 2 x (3 + 4) + 2 x 1 = 41\nLeft: 1 -> the pinion driver\n\n"
        "No Gear joint in the app? Drive the three\nshafts instead: pinion theta, gear A -theta/2,\n"
        "gear B +theta/2 (remove the 2 gear joints).\n\n"
        "Bead + thread + box: free (contact holds the\nbead until the lips open).", fontsize=9.5, va="top", family="monospace")
t = [0, 0.5, 0.575, 0.65, 0.725, 0.8, 2.0]
ang = [0 if ti <= 0.5 else (31 * (1 - math.cos(math.pi * min(ti - 0.5, 0.3) / 0.3))) for ti in t]
drv = [[f"{ti:g}", f"{a:.1f}"] for ti, a in zip(t, ang)]
table(fig.add_axes([0.02, 0.05, 0.25, 0.32]), drv, ["t (s)", "pinion (deg)"], [0.5, 0.5], fs=9, scale=1.5)
ax = fig.add_axes([0.30, 0.05, 0.34, 0.32])
tt = [i / 200 * 2 for i in range(201)]
ax.plot(tt, [0 if x <= 0.5 else 31 * (1 - math.cos(math.pi * min(x - 0.5, 0.3) / 0.3)) for x in tt], "b-")
ax.axhline(pg.calc["release_servo_travel_deg"], color="g", ls="--", lw=0.8)
ax.text(1.0, pg.calc["release_servo_travel_deg"] + 2, "bead release", color="g", fontsize=8)
ax.set_xlabel("time (s)"); ax.set_ylabel("pinion angle (deg)"); ax.grid(alpha=0.3)
ax.set_title("Driver: hold 0.5 s, open 62 deg in 0.3 s (cosine)", fontsize=10)
ax = fig.add_axes([0.67, 0.05, 0.32, 0.32]); ax.axis("off")
ax.text(0, 1, "Outputs and checks", fontsize=11, weight="bold", va="top")
ax.text(0, 0.88, "- Pinion joint torque (expect about\n  0.06 N m holding at 1 g).\n"
        "- Finger angles: equal and opposite.\n- Lip gap vs time; bead release time.\n"
        "- Bead-lip contact force (about 4.9 N\n  vertical per lip at 1 g).\n"
        "- Box drop and swing after release.\n- Duration 2 s, step 0.001 s, gravity -z.",
        fontsize=9.5, va="top", family="monospace")

# ---------------- sheet 9: hand calc ----------------
fig = new_page("Hand calculation and curves", 9)
show_img(fig.add_axes([0.01, 0.42, 0.98, 0.52]), "gripper_curves.png")
rows = [["Load (1 kg x load factor 2)", f"{pg.W:.2f} N"], ["Vertical per lip", f"{pg.W/2:.2f} N"],
        ["Bead contact angle (closed)", f"{pg.calc['bead_contact_angle_deg']} deg -> outward {pg.W/2*math.tan(math.radians(pg.calc['bead_contact_angle_deg'])):.2f} N per lip"],
        ["Crank moment per side (closed)", f"{pg.calc['hold_torque_servo_LF2_Nm']*pg.ratio/2*1000:.1f} N mm"],
        ["Servo holding torque closed", f"{pg.calc['hold_torque_servo_LF2_Nm']:.3f} N m (1 g: {pg.calc['hold_torque_servo_1g_Nm']:.3f})"],
        ["Servo margin (MG996R 0.92 N m)", f"x {pg.calc['servo_margin_LF2']}"],
        ["Release", f"crank {th0:.2f} -> {thr:.2f} deg, servo {pg.calc['release_servo_travel_deg']} deg"],
        ["Full open", f"servo {pg.calc['full_servo_travel_deg']} deg, lip gap {pg.calc['lip_gap_open_mm']}"],
        ["Gear tooth bending (Lewis, x2)", "well below the 37 MPa of the latch design (lower torque)"]]
table(fig.add_axes([0.03, 0.04, 0.60, 0.34]), rows, ["Quantity", "Value"], [0.42, 0.58], fs=9, scale=1.55)
fig.text(0.66, 0.34, "Method", fontsize=11, weight="bold")
fig.text(0.66, 0.31, "Virtual work on each parallelogram: the finger\ntranslates, so the crank moment is\n"
         "  M = L (H cos(theta) + V sin(theta))\nwith V = W/2, H = V tan(contact angle).\n"
         "Both fingers load gear A (via gear B),\nthen the 2:1 pinion halves it.\n"
         "Sharp lip edges, no friction: the torque\nrises near release as the bead wedges\n"
         "the lips apart (it helps the opening).", fontsize=9.5, va="top", family="monospace")

# ---------------- save ----------------
with PdfPages(OUT / "gripper_design_sheets.pdf") as pdf:
    for fig, name in pages:
        fig.savefig(OUT / f"{name}.png", dpi=110)
        pdf.savefig(fig)
        plt.close(fig)
print("saved", OUT / "gripper_design_sheets.pdf", len(pages), "sheets")
