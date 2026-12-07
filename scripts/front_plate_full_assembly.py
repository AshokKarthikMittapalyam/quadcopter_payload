# Purpose: (1) front plate drawing + clearance check against the idle links, finger pins and gears
#          over the full gripper motion; (2) full assembly drawing (front / side / top views,
#          isometric, balloons + BOM) and an exploded view.
# Values are example assumptions (mm); servo values marked MEASURE in rear_plate_assembly_steps.py.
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
import rear_plate_assembly_steps as rp  # noqa: E402  (regenerates the step images)

OUT = HERE.parent / "cad" / "assembly_steps"
H, ZT = pg.MOUNT / 2, pg.Z_TOP
YF0, YF1 = pg.Y_FRONT
Gb, Ib = (-pg.G[0], pg.G[1]), (-pg.I[0], pg.I[1])
CLIP_R = 3.0            # e-clip outside radius on a dia 3 pin (assumption)
TOP_HOLE_Y = -16.0


def seg_dist(p, a, b):
    ax_, az = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * ax_ + (p[1] - a[1]) * az) / (ax_ ** 2 + az ** 2)))
    return math.dist(p, (a[0] + t * ax_, a[1] + t * az))


def poly_dist(p, poly):
    return min(seg_dist(p, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))


ths = np.linspace(pg.OPEN_DEG, pg.th0, 121)
p2_zmax = max(pg.P2(t)[1] for t in ths)
p1_zmax = max(pg.P1(t)[1] for t in ths)
pad_to_idle_pin = min(poly_dist(pg.I, pg.pad_abs(t)) for t in ths)
pad_to_gear_pin = min(poly_dist(pg.G, pg.pad_abs(t)) for t in ths)
idle_to_gear_pin = min(seg_dist(pg.G, pg.I, pg.P2(t)) for t in ths)
pad_xmax_open = -min(min(x for x, _ in pg.pad_abs(t)) for t in ths)

checks = [
    ("Idle pin hole edge to boss edge", pg.IDLE_BOSS_R - 1.5, 2.5),
    ("Idle pin hole edge to gear pin hole edge", math.dist(pg.I, pg.G) - 3.0, 3.0),
    ("Gear pin hole edge to plate bottom", 0 - 1.5 - pg.FRONT_BOT, 3.0),
    ("Gear pin hole edge to plate side", H - Gb[0] - 1.5, 3.0),
    ("Idle link to front plate (y gap)", pg.Y_IDLE[0] - YF1, 0.3),
    ("P2 pin e-clip to plate bottom edge (z, all positions)", pg.FRONT_BOT - (p2_zmax + CLIP_R), 1.0),
    ("P1 pin to plate bottom edge (z, all positions)", pg.FRONT_BOT - (p1_zmax + 1.5), 1.0),
    ("Top plate M3 hole edge to front plate face (y)", abs(TOP_HOLE_Y) - abs(YF0) - 1.7, 2.0),
    ("Finger outline to idle pin (all positions)", pad_to_idle_pin - 1.5, 1.0),
    ("Finger outline to gear pin (all positions)", pad_to_gear_pin - 1.5, 1.0),
    ("Idle link centre line to gear pin (all positions)", idle_to_gear_pin - 2.5 - 1.5, 1.0),
]
for n, v, need in checks:
    print(f"{n:55s} {v:7.2f}  need > {need}")


# ---------------- front plate sheet ----------------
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


def table(ax, rows, header, widths, fs=8, scale=1.3):
    ax.axis("off")
    t = ax.table(cellText=rows, colLabels=header, loc="upper center", cellLoc="left", colWidths=widths)
    t.auto_set_font_size(False); t.set_fontsize(fs); t.scale(1, scale)
    for (r, c), cell in t.get_celld().items():
        if r == 0:
            cell.set_facecolor("#dde5f0"); cell.set_text_props(weight="bold")
        elif header[-1] == "" and c == len(header) - 1:
            cell.set_facecolor("#d8f0d8" if cell.get_text().get_text() == "OK" else "#f6d0d0")


fig = plt.figure(figsize=(16.5, 11.7))
fig.text(0.5, 0.975, "Front plate (bracket part, y = -10..-7) - drawing and clearance check", ha="center",
         va="top", fontsize=14, weight="bold")
ax = fig.add_axes([0.02, 0.36, 0.46, 0.58])
for t, col in [(pg.th0, "#4c72b0"), (pg.OPEN_DEG, "#9ab0d6")]:
    ax.add_patch(plt.Polygon(pg.link_poly(pg.I, pg.P2(t)), fc="none", ec=col, ls="--", lw=0.7))
    ax.add_patch(plt.Polygon(pg.pad_abs(t), fc="none", ec=col, ls=":", lw=0.7))
    ax.add_patch(plt.Circle(pg.P2(t), CLIP_R, fc="none", ec="#c44e52", lw=0.7))
ax.add_patch(plt.Polygon(pg.FRONT_POLY, fc="#eeeeee", ec="k", lw=1.0, alpha=0.9))
ax.add_patch(plt.Rectangle((-H, ZT), 40, 3, fc="#cccccc", ec="k", lw=0.8))
for c in [pg.G, Gb, pg.I, Ib]:
    rp.hole(ax, c, 3.0)
ax.text(Ib[0] - 3, Ib[1] + 2.6, "2 x dia 3 H7", fontsize=7.5)
ax.text(Gb[0] - 3, -3.4, "2 x dia 3 H7", fontsize=7.5)
ax.text(-H + 1, ZT - 3, "joins the top plate (fillet R2 behind)", fontsize=7)
ax.text(pg.P2(pg.OPEN_DEG)[0] - 4, pg.P2(pg.OPEN_DEG)[1] - 5, "P2 e-clip\nswept (red)", fontsize=7, color="#c44e52")
ax.text(-H + 1, -20, "dashed: idle link / finger,\nclosed (dark) and open (light)", fontsize=7, color="#4c72b0")
dim(ax, (-H, pg.FRONT_BOT), (H, pg.FRONT_BOT), -3.5, "40")
dim(ax, (-H - pg.IDLE_BOSS_R + 3, 8), (H + pg.IDLE_BOSS_R - 3, 8), 8.5,
    f"{2 * (-pg.I[0] + pg.IDLE_BOSS_R):.0f} over bosses")
dim(ax, pg.I, Ib, 4.5, "34")
dim(ax, pg.G, Gb, -3.2, "18")
dim(ax, (H, pg.FRONT_BOT), (H, ZT), 4.5, f"{ZT - pg.FRONT_BOT:.2f}", horiz=False)
dim(ax, (-H, 0), (-H, pg.FRONT_BOT), -4.5, f"{-pg.FRONT_BOT:g}", horiz=False)
dim(ax, (-H, 0), (-H, 8), -4.5, "8", horiz=False)
ax.text(Ib[0] + 1, Ib[1] - 6.5, f"R{pg.IDLE_BOSS_R:g}", fontsize=7.5)
ax.set_xlim(-36, 36); ax.set_ylim(-46, ZT + 10); ax.set_aspect("equal"); ax.grid(alpha=0.15)
ax.set_title("Front view (from the -y side)", fontsize=10)
ax.set_xlabel("x", fontsize=8); ax.set_ylabel("z", fontsize=8); ax.tick_params(labelsize=7)

ax = fig.add_axes([0.50, 0.36, 0.48, 0.58])
for name, (y0, y1), col, z0, z1 in [
        ("front plate", pg.Y_FRONT, "#bbbbbb", pg.FRONT_BOT, ZT), ("idle link", pg.Y_IDLE, "#64b5cd", -16, 10.5),
        ("finger", pg.Y_PAD, "#4c72b0", -43.4, -13.4), ("crank", pg.Y_CRANK, "#8172b2", -26.5, 4),
        ("gear", pg.Y_GEAR, "#dd8452", -9.75, 9.75), ("rear plate", pg.Y_PLATE, "#bbbbbb", -14, ZT)]:
    ax.add_patch(plt.Rectangle((y0, z0), y1 - y0, z1 - z0, fc=col, ec="k", lw=0.6, alpha=0.6))
    ax.text((y0 + y1) / 2, z0 - 1.5, name, fontsize=7, rotation=90, ha="center", va="top")
ax.add_patch(plt.Rectangle((-H, ZT), 40, 3, fc="#bbbbbb", ec="k", lw=0.6))
for z, y0, y1 in [(0, YF0 - 0.5, pg.Y_PLATE[1] + 0.5), (8, YF0 - 0.5, pg.Y_IDLE[1] + 0.5)]:
    ax.add_patch(plt.Rectangle((y0, z - 1.5), y1 - y0, 3, fc="#555555", ec="k", lw=0.5))
ax.text(pg.Y_PLATE[1] + 1, 0, "gear pin dia 3 x 28.5 (+0.5 each end)", fontsize=7, va="center")
ax.text(pg.Y_IDLE[1] + 1, 8, "idle pin dia 3 x 7", fontsize=7, va="center")
dim(ax, (YF0, ZT + 3), (YF1, ZT + 3), 2.5, "3")
dim(ax, (YF1, -16), (pg.Y_IDLE[0], -16), -6, "0.5 gap")
dim(ax, (YF0, pg.FRONT_BOT), (YF0, ZT), -4, f"{ZT - pg.FRONT_BOT:.2f}", horiz=False)
ax.set_xlim(-24, 42); ax.set_ylim(-48, ZT + 10); ax.set_aspect("equal"); ax.grid(alpha=0.15)
ax.set_title("Side view (layers along the pins, x into the page)", fontsize=10)
ax.set_xlabel("y", fontsize=8); ax.set_ylabel("z", fontsize=8); ax.tick_params(labelsize=7)

table(fig.add_axes([0.02, 0.03, 0.52, 0.30]),
      [[n, f"{v:.2f}", f"> {need:g}", "OK" if v > need else "LOW"] for n, v, need in checks],
      ["Clearance over the full motion (example geometry)", "mm", "aim", ""], [0.62, 0.12, 0.14, 0.12], fs=8)
ax = fig.add_axes([0.57, 0.03, 0.41, 0.30]); ax.axis("off")
ax.text(0, 1, "Front plate summary", fontsize=11, weight="bold", va="top")
ax.text(0, 0.9,
        f"- 3 thick, 40 wide, z = {pg.FRONT_BOT:g} to the top plate ({ZT:.2f}).\n"
        f"- R{pg.IDLE_BOSS_R:g} bosses round the idle pins (x = +-17, z = 8): with a\n"
        "  plain 40 wide plate only 1.5 of wall was left at the edge.\n"
        "- 4 holes dia 3 H7: gear pins (+-9, 0), idle pins (+-17, 8).\n"
        "- Only pins pass through the y = -10..-7 layer; the idle links\n"
        "  run 0.5 behind it, fingers and cranks further back.\n"
        f"- Bottom edge z = {pg.FRONT_BOT:g}: the P2 e-clips stay "
        f"{pg.FRONT_BOT - (p2_zmax + CLIP_R):.1f} below it.\n"
        "- Gear pins: press fit here and in the rear plate; idle pins:\n"
        "  press fit here only (cantilever 4, idle link turns on it).\n"
        "- Sketch in CATIA: rectangle 40 x 31.03, two circles R4.5 on the\n"
        "  idle pin centres, Quick Trim, Pad 3 towards +y from y = -10.",
        fontsize=9, va="top", family="monospace")
fig.text(0.985, 0.01, "mm | example values, assumptions until confirmed", ha="right", fontsize=8, color="#555555")
fig.savefig(OUT / "front_plate_check.png", dpi=110)
plt.close(fig)

# ---------------- full assembly drawing ----------------
P = rp.PARTS
P["bracket"][1] = (pg.FRONT_POLY, YF0, YF1, "#9fb3c8")
GROUPS = [  # (BOM number, label, items)
    (1, "Bracket", P["bracket"]), (2, "Servo + standoffs", P["servo"]), (3, "Pinion", P["pinion"]),
    (4, "Gear A + crank", P["gear A"]), (5, "Gear B + crank", P["gear B"]),
    (6, "Idle links", P["idle links"][:2]), (7, "Fingers", P["fingers"][:2]),
    (8, "Gear pins", P["gear pins"]), (9, "Idle pins", P["idle links"][2:]),
    (10, "P1 pins", P["fingers"][2:4]), (11, "P2 pins", P["fingers"][4:6])]
ITEMS = [(n, poly, y0, y1, col) for n, _, its in GROUPS for poly, y0, y1, col in its]
bead_c = (0.0, pg.bead_z)


def bounds(poly):
    xs, zs = [p[0] for p in poly], [p[1] for p in poly]
    return min(xs), max(xs), min(zs), max(zs)


fig = plt.figure(figsize=(16.5, 11.7))
fig.text(0.5, 0.975, "Full assembly - parallelogram payload gripper on the 40 x 40 mount (closed position)",
         ha="center", va="top", fontsize=14, weight="bold")

# front view: draw far (large y) to near (small y); bracket see-through
ax = fig.add_axes([0.01, 0.40, 0.36, 0.52])
for n, poly, y0, y1, col in sorted(ITEMS, key=lambda it: -it[2]):
    ax.add_patch(plt.Polygon(poly, fc=col, ec="k", lw=0.4, alpha=0.25 if n == 1 else 0.9))
ax.add_patch(plt.Circle(bead_c, pg.BEAD_D / 2, fc="#55a868", ec="k", lw=0.5))
ax.plot([0, 0], [pg.bead_z - 4, -62], color="#2a7a3a", lw=1.2)
ax.add_patch(plt.Rectangle((-H, ZT + 3), 40, 12, fc="#999999", alpha=0.15, ec="#777777", ls="--"))
ax.text(0, ZT + 9, "mount block (yours)", ha="center", fontsize=7, color="#555555")
balloons = {1: ((-H + 2, 20), (-32, 34)), 2: ((24, 13.7), (33, 30)), 3: ((-10, 13.7), (-28, 22)),
            4: ((-9, -6), (-32, -2)), 5: ((9, -6), (32, -2)), 6: ((-16, -2), (-32, 8)),
            7: ((-8, -35), (-30, -40)), 8: ((9, 0), (32, 8)), 9: ((17, 8), (32, 17)),
            10: ((6.5, -23.9), (30, -22)), 11: ((14.5, -15.9), (32, -12)), 13: ((0, -48), (20, -52))}
for k, (tip, at) in balloons.items():
    ax.annotate("", tip, at, arrowprops=dict(arrowstyle="-", lw=0.6, color="k"))
    ax.add_patch(plt.Circle(at, 2.4, fc="white", ec="k", lw=0.7, zorder=5))
    ax.text(*at, str(k), ha="center", va="center", fontsize=7.5, zorder=6)
z_bot = pg.P1(pg.th0)[1] + pg.LIP_BOT
dim(ax, (-H, z_bot), (H, z_bot), -10, "40 (bracket)")
dim(ax, (pg.P1(pg.th0)[0] + pg.LIP_IN, z_bot), (-pg.P1(pg.th0)[0] - pg.LIP_IN, z_bot), -4, "3")
dim(ax, (-36, ZT + 3), (-36, z_bot), 0, f"{ZT + 3 - z_bot:.1f}", horiz=False)
ax.set_xlim(-40, 40); ax.set_ylim(-66, ZT + 18); ax.set_aspect("equal"); ax.grid(alpha=0.12)
ax.set_title("Front view (-y side, bracket see-through)", fontsize=10); ax.tick_params(labelsize=6)

# side view (from +x): bounding rectangles, far (small x) first
ax = fig.add_axes([0.37, 0.40, 0.33, 0.52])
for n, poly, y0, y1, col in sorted(ITEMS, key=lambda it: bounds(it[1])[1]):
    x0, x1, z0, z1 = bounds(poly)
    ax.add_patch(plt.Rectangle((y0, z0), y1 - y0, z1 - z0, fc=col, ec="k", lw=0.4, alpha=0.3 if n == 1 else 0.85))
ax.add_patch(plt.Circle((0, pg.bead_z), pg.BEAD_D / 2, fc="#55a868", ec="k", lw=0.5))
ax.plot([0, 0], [pg.bead_z - 4, -62], color="#2a7a3a", lw=1.2)
dim(ax, (YF0, z_bot), (pg.Y_SERVO[1], z_bot), -8, f"{pg.Y_SERVO[1] - YF0:.1f} (front plate face to servo end)")
dim(ax, (-H, ZT + 3), (H, ZT + 3), 3, "40 top plate")
ax.set_xlim(-24, 62); ax.set_ylim(-66, ZT + 18); ax.set_aspect("equal"); ax.grid(alpha=0.12)
ax.set_title("Side view (from +x)", fontsize=10); ax.set_xlabel("y", fontsize=8); ax.tick_params(labelsize=6)

# top view (from +z): bounding rectangles, low parts first
ax = fig.add_axes([0.70, 0.53, 0.29, 0.39])
for n, poly, y0, y1, col in sorted(ITEMS, key=lambda it: bounds(it[1])[3]):
    x0, x1, z0, z1 = bounds(poly)
    ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, fc=col, ec="k", lw=0.4, alpha=0.25 if n == 1 else 0.85))
for x, y in [(sx * 16, sy) for sx in (-1, 1) for sy in (TOP_HOLE_Y, 12)]:
    rp.hole(ax, (x, y), 3.4)
servo_x = (rp.S_CX - rp.EAR_SPAN / 2, rp.S_CX + rp.EAR_SPAN / 2)
dim(ax, (servo_x[0], pg.Y_SERVO[1]), (servo_x[1], pg.Y_SERVO[1]), 3, f"{rp.EAR_SPAN:g} servo ears (MEASURE)")
dim(ax, (rp.RW[0], -H), (rp.RW[1], -H), -8, f"{rp.RW[1] - rp.RW[0]:.1f} rear plate band")
ax.set_xlim(-36, 36); ax.set_ylim(-32, 64); ax.set_aspect("equal"); ax.grid(alpha=0.12)
ax.set_title("Top view (from +z, top plate see-through)", fontsize=10); ax.set_ylabel("y", fontsize=8)
ax.tick_params(labelsize=6)

# isometric
ax = fig.add_axes([0.70, 0.03, 0.29, 0.47], projection="3d")
rp.draw(ax, list(P.keys()), list(P.keys()), (16, -50), "Isometric (closed)", payload=False,
        lims=((-32, 32), (-20, 60), (-50, 45)))
pg.sphere(ax, (0, 0, pg.bead_z), pg.BEAD_D / 2, "#55a868")

# BOM
rows = [["1", "Bracket (top + front + rear plate)", "1", "Al 6061 / PETG-CF"],
        ["2", "Servo MG996R + 4 standoffs M3 dia 5 x h_f", "1 + 4", "bought"],
        ["3", "Pinion m0.75 z12 x+0.3, hub dia 10", "1", "steel / brass"],
        ["4", "Gear A + crank (left), m0.75 z24", "1", "Al 7075 / brass"],
        ["5", "Gear B + crank (right), m0.75 z24", "1", "Al 7075 / brass"],
        ["6", "Idle link 24 c/c, 5 x 3", "2", "Al 6061"], ["7", "Finger left / right, 6 thick", "1 + 1", "Al 6061"],
        ["8", "Pin dia 3 x 28.5 (gear), flush both faces", "2", "steel dowel"],
        ["9", "Pin dia 3 x 7 (idle)", "2", "steel dowel"],
        ["10", "Pin dia 3 x 11 (P1), e-clip grooves 9.5 apart", "2 + 4 clips", "steel"],
        ["11", "Pin dia 3 x 11 (P2), e-clip grooves 9.5 apart", "2 + 4 clips", "steel"],
        ["12", "Screw M3 x 8 (bracket to mount)", "4", "steel"], ["13", "Bead dia 8 + thread dia 1.5 x 150", "1", "-"],
        ["14", "Payload box 120 x 120 x 100, 1 kg", "1", "-"]]
table(fig.add_axes([0.02, 0.02, 0.66, 0.35]), rows, ["#", "Part", "Qty", "Material"], [0.05, 0.55, 0.1, 0.3],
      fs=8.5, scale=1.32)
fig.text(0.985, 0.005, "mm | example values, assumptions until confirmed",
         ha="right", fontsize=8, color="#555555")
fig.savefig(OUT / "full_assembly_drawing.png", dpi=110)
plt.close(fig)

# ---------------- exploded view ----------------
from mpl_toolkits.mplot3d import proj3d  # noqa: E402

# (dx outward from the centre line, dy, dz); dx sign follows the side of each item
EXPLODE = {1: (0, 0, 0), 2: (0, 40, 0), 3: (0, 0, 42), 4: (14, 0, -30), 5: (14, 0, -30), 6: (24, -30, 0),
           7: (12, 0, -58), 8: (0, -48, 0), 9: (8, -48, 32), 10: (10, -30, -58), 11: (10, -48, -50)}


def offset(n, poly):
    dx, dy, dz = EXPLODE[n]
    x0, x1, _, _ = bounds(poly)
    return (math.copysign(dx, (x0 + x1) / 2) if dx else 0.0), dy, dz


fig = plt.figure(figsize=(13, 11))
ax = fig.add_subplot(111, projection="3d")
xl, yl, zl = (-55, 55), (-75, 100), (-110, 75)
ax.set_xlim(*xl); ax.set_ylim(*yl); ax.set_zlim(*zl)
ax.set_box_aspect((xl[1] - xl[0], yl[1] - yl[0], zl[1] - zl[0]))
ax.view_init(elev=18, azim=-45)
labels = []
for n, label, its in GROUPS:
    for k, (poly, y0, y1, col) in enumerate(its):
        dx, dy, dz = offset(n, poly)
        pg.extrude(ax, [(x + dx, z + dz) for x, z in poly], y0 + dy, y1 + dy, col, 0.35 if n == 1 else 0.95)
        x0, x1, z0, z1 = bounds(poly)
        cx, cy, cz = (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2
        if n != 1 and k < 2:
            ax.plot([cx, cx + dx], [cy, cy + dy], [cz, cz + dz], "k--", lw=0.5)
        if k == 0:
            labels.append((f"{n} {label}", (cx + dx, cy + dy, z1 + dz + 3)))
fig.canvas.draw()
for text, (x, y, z) in labels:
    u, v, _ = proj3d.proj_transform(x, y, z, ax.get_proj())
    ax.annotate(text, (u, v), fontsize=8.5, ha="center", zorder=100, annotation_clip=False,
                bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#888888", lw=0.5))
ax.set_title("Exploded view - numbers match the BOM (dashed: path into the assembly)", fontsize=11)
fig.savefig(OUT / "exploded_view.png", dpi=110, bbox_inches="tight")
plt.close(fig)

(OUT / "front_plate_check.json").write_text(json.dumps(
    {"front_plate": {"y": [YF0, YF1], "z": [pg.FRONT_BOT, round(ZT, 2)], "width": pg.MOUNT,
                     "idle_boss_R": pg.IDLE_BOSS_R, "holes_d3": [list(pg.G), list(Gb), list(pg.I), list(Ib)],
                     "outline": [[round(x, 3), round(z, 3)] for x, z in pg.FRONT_POLY]},
     "clearances_mm": {n: round(v, 2) for n, v, _ in checks}}, indent=2))
print("saved front_plate_check.png, full_assembly_drawing.png, exploded_view.png")
