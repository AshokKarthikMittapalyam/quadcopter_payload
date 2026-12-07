# Purpose: pinion-driven parallelogram-linkage gripper for the 40 x 40 payload mount. The payload
#          hangs on a thread with a bead (knot); the fingertip lips hold the bead and release it
#          when the jaws open. Kinematics, hand calculation, 3D sketch (closed / release / open),
#          a dimensioned reference sheet and curves.
# All dimensions are example assumptions in mm. Front view: x sideways, z up, z = 0 at the gear
# pivots, y = pin axis. Left side shown; right side is the mirror (x -> -x).
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

OUT = Path(__file__).resolve().parents[1] / "cad" / "concept"

# ---------------- parameters (assumptions) ----------------
MOUNT = 40.0
m, z_f, z_p = 0.75, 24, 12
rf, rp = z_f * m / 2, z_p * m / 2
ratio = z_f / z_p
G = (-9.0, 0.0)                 # gear A pivot = crank pivot
I = (-17.0, 8.0)                # idle-link fixed pivot (ground link G->I at 135 deg: never collinear)
P_pin = (-10.0, 13.68)          # servo pinion (profile shift +0.3, working centre 13.713)
L = 24.0                        # crank and idle link length
BEAD_D, THREAD_D = 8.0, 1.5
GAP_CLOSED = 3.0                # lip gap: thread passes, bead does not
OPEN_DEG = -25.0                # crank angle when fully open (0 = straight down)
W = 1.0 * 9.81 * 2.0            # 1 kg x load factor 2
THREAD_LEN = 150.0

# pad outline relative to the crank-pad pin P1 (+x towards the centre for the left pad)
LIP_IN = 5.0                    # lip inner face
BODY_IN = 1.0                   # pocket wall
LIP_TOP, LIP_BOT = -16.0, -19.5
PAD = [(-10.5, 10.5), (-5.5, 10.5), (2.5, 2.5), (BODY_IN, -1.0), (BODY_IN, LIP_TOP + 0.8),
       (LIP_IN, LIP_TOP), (LIP_IN, LIP_BOT), (-3.0, LIP_BOT), (-3.0, -2.0), (-10.5, 5.5)]
DGI = (I[0] - G[0], I[1] - G[1])  # pad pin P2 = P1 + DGI (parallelogram)

# layers along y (bead and thread on y = 0, the mount centre)
Y_IDLE = (-6.5, -3.5)
Y_PAD = (-3.0, 3.0)
Y_CRANK = (3.5, 6.5)
Y_GEAR = (7.0, 15.0)
Y_PLATE = (15.5, 18.5)
Y_FRONT = (-10.0, -7.0)
Y_SERVO = (18.5, 56.4)
SERVO = dict(L=40.7, W=19.7, shaft_from_end=10.0, stall=0.92)
Z_TOP = P_pin[1] + SERVO["W"] / 2 + 1.5

# front plate outline (x, z): 40 wide, R4.5 bosses round the idle pins keep 3 of wall at the edge
FRONT_BOT, IDLE_BOSS_R = -6.0, 4.5


def _front_poly():
    h = MOUNT / 2
    dz = math.sqrt(IDLE_BOSS_R ** 2 - (h + I[0]) ** 2)
    a = math.atan2(dz, h + I[0])
    arc = [(-I[0] + IDLE_BOSS_R * math.cos(t), I[1] + IDLE_BOSS_R * math.sin(t))
           for t in np.linspace(-a, a, 15)]
    return ([(-h, FRONT_BOT), (h, FRONT_BOT)] + arc + [(h, Z_TOP), (-h, Z_TOP)]
            + [(-x, z) for x, z in reversed(arc)])


FRONT_POLY = _front_poly()


def P1(th_deg):
    t = math.radians(th_deg)
    return (G[0] + L * math.sin(t), G[1] - L * math.cos(t))


def P2(th_deg):
    p = P1(th_deg)
    return (p[0] + DGI[0], p[1] + DGI[1])


def lip_gap(th_deg):
    return -2 * (P1(th_deg)[0] + LIP_IN)


# closed crank angle from the closed lip gap
th0 = math.degrees(math.asin((-GAP_CLOSED / 2 - LIP_IN - G[0]) / L))
th_rel = math.degrees(math.asin((-(BEAD_D + 1) / 2 - LIP_IN - G[0]) / L))


def hold_torque(th_deg):
    """servo torque (N mm) holding the bead at crank angle th (both pads, 2:1 gears)"""
    half = lip_gap(th_deg) / 2
    if half >= BEAD_D / 2 * 0.95:
        return float("nan")
    phi = math.asin(half / (BEAD_D / 2))
    V = W / 2
    H = V * math.tan(phi)
    t = math.radians(th_deg)
    q = L * (H * math.cos(t) + V * math.sin(t))   # opening moment on one crank
    return 2 * q / ratio


def ang_between(u, v):
    return math.degrees(math.acos((u[0] * v[0] + u[1] * v[1]) / (math.hypot(*u) * math.hypot(*v))))


ths = np.linspace(th0, OPEN_DEG, 200)
gaps = [lip_gap(t) for t in ths]
torq = [hold_torque(t) for t in ths]
sing_margin = min(min(ang_between((math.sin(math.radians(t)), -math.cos(math.radians(t))), DGI),
                      180 - ang_between((math.sin(math.radians(t)), -math.cos(math.radians(t))), DGI)) for t in ths)
p1c = P1(th0)
lip_top_z = p1c[1] + LIP_TOP
bead_z = lip_top_z + math.sqrt((BEAD_D / 2) ** 2 - (GAP_CLOSED / 2) ** 2)
T0 = hold_torque(th0)
calc = {
    "gear_pivot_A_mm": G, "idle_pivot_A_mm": I, "pinion_centre_mm": P_pin, "link_length_mm": L,
    "ground_link_G_to_I_mm": [DGI[0], DGI[1], round(math.hypot(*DGI), 2)],
    "closed_crank_deg": round(th0, 2), "release_crank_deg": round(th_rel, 2), "open_crank_deg": OPEN_DEG,
    "release_servo_travel_deg": round((th0 - th_rel) * ratio, 1),
    "full_servo_travel_deg": round((th0 - OPEN_DEG) * ratio, 1),
    "lip_gap_closed_mm": GAP_CLOSED, "lip_gap_open_mm": round(lip_gap(OPEN_DEG), 1),
    "P1_closed_mm": [round(v, 2) for v in p1c], "P2_closed_mm": [round(v, 2) for v in P2(th0)],
    "P1_open_mm": [round(v, 2) for v in P1(OPEN_DEG)], "P2_open_mm": [round(v, 2) for v in P2(OPEN_DEG)],
    "pad_vertical_travel_mm": round(P1(OPEN_DEG)[1] - p1c[1], 2),
    "bead_centre_z_closed_mm": round(bead_z, 2), "lip_top_z_closed_mm": round(lip_top_z, 2),
    "singularity_margin_deg": round(sing_margin, 1),
    "load_N": round(W, 2),
    "bead_contact_angle_deg": round(math.degrees(math.asin(GAP_CLOSED / BEAD_D)), 1),
    "hold_torque_servo_LF2_Nm": round(T0 / 1000, 4), "hold_torque_servo_1g_Nm": round(T0 / 2000, 4),
    "servo_margin_LF2": round(SERVO["stall"] / (T0 / 1000), 1),
    "pad_outline_rel_P1": PAD,
    "gripper_depth_below_adapter_mm": round(Z_TOP + 3 - (p1c[1] + LIP_BOT), 1),
}
(Path(__file__).parent / "parallelogram_gripper.json").write_text(json.dumps(calc, indent=2))
for k, v in calc.items():
    if k != "pad_outline_rel_P1":
        print(f"{k}: {v}")


# ---------------- drawing helpers ----------------
def gear(z, r, c, phase, rot=0.0):
    pa = 360 / z
    pts = []
    for i in range(z):
        t = phase + i * pa
        for a, rad in [(-0.5, r - 1.25 * m), (-0.25, r - 1.25 * m), (-0.12, r + m), (0.12, r + m), (0.25, r - 1.25 * m)]:
            ang = math.radians(t + a * pa + rot)
            pts.append((c[0] + rad * math.cos(ang), c[1] + rad * math.sin(ang)))
    return pts


def link_poly(a, b, w=5.0):
    dx, dz = b[0] - a[0], b[1] - a[1]
    n = math.hypot(dx, dz)
    nx, nz = -dz / n * w / 2, dx / n * w / 2
    cap = []
    for c, start in [(b, math.atan2(nz, nx)), (a, math.atan2(-nz, -nx))]:
        for k in range(10):
            ang = start - math.pi * k / 9
            cap.append((c[0] + w / 2 * math.cos(ang), c[1] + w / 2 * math.sin(ang)))
    return cap


def mirror(poly):
    return [(-x, z) for x, z in poly]


def pad_abs(th):
    p = P1(th)
    return [(p[0] + x, p[1] + z) for x, z in PAD]


def state(th):
    pin_ang = math.degrees(math.atan2(P_pin[1] - G[1], P_pin[0] - G[0]))
    dth = th - th0
    gA = gear(z_f, rf, G, pin_ang, dth)
    gB = gear(z_f, rf, (-G[0], G[1]), 180 - pin_ang + 7.5, -dth)
    gP = gear(z_p, rp, P_pin, pin_ang + 195, -dth * ratio)
    crankA, idleA, padA = link_poly(G, P1(th)), link_poly(I, P2(th)), pad_abs(th)
    return [("gear A", gA, Y_GEAR, "#dd8452"), ("gear B", gB, Y_GEAR, "#dd8452"), ("pinion", gP, Y_GEAR, "#c44e52"),
            ("crank A", crankA, Y_CRANK, "#8172b2"), ("crank B", mirror(crankA), Y_CRANK, "#8172b2"),
            ("pad A", padA, Y_PAD, "#4c72b0"), ("pad B", mirror(padA), Y_PAD, "#4c72b0"),
            ("idle A", idleA, Y_IDLE, "#64b5cd"), ("idle B", mirror(idleA), Y_IDLE, "#64b5cd")]


def circle(c, r, n=24):
    return [(c[0] + r * math.cos(2 * math.pi * k / n), c[1] + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


def extrude(ax, poly, y0, y1, color, alpha=0.95):
    bot = [(x, y0, z) for x, z in poly]
    top = [(x, y1, z) for x, z in poly]
    faces = [bot, top] + [[bot[i], bot[(i + 1) % len(poly)], top[(i + 1) % len(poly)], top[i]] for i in range(len(poly))]
    ax.add_collection3d(Poly3DCollection(faces, facecolor=color, edgecolor="k", linewidths=0.12, alpha=alpha))


def box3(ax, x0, x1, y0, y1, z0, z1, color, alpha):
    extrude(ax, [(x0, z0), (x1, z0), (x1, z1), (x0, z1)], y0, y1, color, alpha)


def sphere(ax, c, r, color):
    u, v = np.mgrid[0:2 * np.pi:20j, 0:np.pi:10j]
    ax.plot_surface(c[0] + r * np.cos(u) * np.sin(v), c[1] + r * np.sin(u) * np.sin(v), c[2] + r * np.cos(v),
                    color=color, linewidth=0)


def draw3d(ax, th, title, bead_drop=0.0):
    h = MOUNT / 2
    box3(ax, -h, h, -h, h, Z_TOP + 3, Z_TOP + 23, "#999999", 0.12)
    box3(ax, -h, h, -h, h, Z_TOP, Z_TOP + 3, "#bbbbbb", 0.3)
    box3(ax, -h, h, Y_PLATE[0], Y_PLATE[1], -14, Z_TOP, "#bbbbbb", 0.22)
    box3(ax, -h, h, Y_FRONT[0], Y_FRONT[1], -6, Z_TOP, "#bbbbbb", 0.10)
    sx0 = P_pin[0] - SERVO["shaft_from_end"]
    box3(ax, sx0, sx0 + SERVO["L"], Y_SERVO[0], Y_SERVO[1], P_pin[1] - SERVO["W"] / 2, P_pin[1] + SERVO["W"] / 2, "#333333", 0.8)
    for name, poly, (y0, y1), col in state(th):
        extrude(ax, poly, y0, y1, col)
    for c in [G, (-G[0], G[1])]:
        extrude(ax, circle(c, 1.5, 12), Y_FRONT[0], Y_PLATE[1], "#777777")
    for c in [I, (-I[0], I[1])]:
        extrude(ax, circle(c, 1.5, 12), Y_FRONT[0], Y_IDLE[1] + 0.5, "#777777")
    bz = bead_z - bead_drop
    sphere(ax, (0, 0, bz), BEAD_D / 2, "#55a868")
    ax.plot([0, 0], [0, 0], [bz - BEAD_D / 2, bz - 60], color="#2a7a3a", lw=1.5)
    ax.set_xlim(-32, 32); ax.set_ylim(-20, 60); ax.set_zlim(-75, 50)
    ax.set_box_aspect((64, 80, 125)); ax.view_init(elev=16, azim=-62)
    ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
    ax.set_title(title, fontsize=9)


fig = plt.figure(figsize=(16, 7))
draw3d(fig.add_subplot(1, 3, 1, projection="3d"), th0, "Closed: bead held on the fingertip lips")
draw3d(fig.add_subplot(1, 3, 2, projection="3d"), th_rel, f"Release: servo {calc['release_servo_travel_deg']:.0f} deg, lip gap {BEAD_D+1:.0f}", 6)
draw3d(fig.add_subplot(1, 3, 3, projection="3d"), OPEN_DEG, f"Open: servo {calc['full_servo_travel_deg']:.0f} deg, lip gap {lip_gap(OPEN_DEG):.0f}", 40)
fig.suptitle("Pinion-driven parallelogram gripper for the 40 x 40 mount (example, mm). Orange gears, red pinion, "
             "purple cranks (on the gears), light-blue idle links, blue parallel fingers, green bead + thread", fontsize=9)
fig.tight_layout()
fig.savefig(OUT / "gripper_3d.png", dpi=140)
plt.close(fig)


# ---------------- reference sheet ----------------
def dim(ax, p1, p2, off, text, horiz=True, fs=7):
    if horiz:
        y = p1[1] + off
        ax.annotate("", (p1[0], y), (p2[0], y), arrowprops=dict(arrowstyle="<->", lw=0.7))
        ax.plot([p1[0], p1[0]], [p1[1], y], "k:", lw=0.4); ax.plot([p2[0], p2[0]], [p2[1], y], "k:", lw=0.4)
        ax.text((p1[0] + p2[0]) / 2, y + 0.6, text, ha="center", fontsize=fs)
    else:
        x = p1[0] + off
        ax.annotate("", (x, p1[1]), (x, p2[1]), arrowprops=dict(arrowstyle="<->", lw=0.7))
        ax.plot([p1[0], x], [p1[1], p1[1]], "k:", lw=0.4); ax.plot([p2[0], x], [p2[1], p2[1]], "k:", lw=0.4)
        ax.text(x + 0.6, (p1[1] + p2[1]) / 2, text, va="center", fontsize=fs, rotation=90)


fig = plt.figure(figsize=(16.5, 11.7))
gs = fig.add_gridspec(2, 3, height_ratios=[1.3, 1])
h = MOUNT / 2

# A front view closed + open ghost
ax = fig.add_subplot(gs[0, 0])
ax.add_patch(plt.Rectangle((-h, Z_TOP), MOUNT, 3, fc="#cccccc", ec="k", lw=0.6))
ax.add_patch(plt.Rectangle((-h, -14), MOUNT, Z_TOP + 14, fc="#f4f4f4", ec="#999999"))
for name, poly, _, col in state(OPEN_DEG):
    if "pad" in name or "crank" in name or "idle" in name:
        ax.add_patch(plt.Polygon(poly, fc="none", ec="#aaaaaa", lw=0.6, ls="--"))
for name, poly, _, col in state(th0):
    ax.add_patch(plt.Polygon(poly, fc=col, ec="k", lw=0.4, alpha=0.85))
for c in [G, (-G[0], G[1]), I, (-I[0], I[1]), P1(th0), mirror([P1(th0)])[0], P2(th0), mirror([P2(th0)])[0], P_pin]:
    ax.add_patch(plt.Circle(c, 1.5, fc="white", ec="k", lw=0.5))
ax.add_patch(plt.Circle((0, bead_z), BEAD_D / 2, fc="#55a868", ec="k"))
ax.plot([0, 0], [bead_z - BEAD_D / 2, -80], color="#2a7a3a", lw=1.5)
dim(ax, (-h, Z_TOP + 3), (h, Z_TOP + 3), 3, "40")
dim(ax, G, (-G[0], 0), -3, "18")
dim(ax, I, (-I[0], I[1]), 3, "34")
dim(ax, (-h, 0), (-h, I[1]), -4, f"{I[1]:.0f}", horiz=False)
dim(ax, (-GAP_CLOSED / 2, p1c[1] + LIP_BOT), (GAP_CLOSED / 2, p1c[1] + LIP_BOT), -4, f"gap {GAP_CLOSED:.0f}")
dim(ax, (h, 0), (h, p1c[1]), 4, f"{-p1c[1]:.2f}", horiz=False)
ax.text(G[0] - 13, -12, f"crank L {L:.0f}\nidle L {L:.0f}", fontsize=7)
ax.text(5, bead_z + 1, f"bead dia {BEAD_D:.0f}", fontsize=7)
ax.text(1.5, -72, f"thread dia {THREAD_D}\n{THREAD_LEN:.0f} to the 1 kg box", fontsize=7)
ax.text(-31, -78, "dashed: fully open", fontsize=7, color="#888888")
ax.set_xlim(-34, 34); ax.set_ylim(-82, Z_TOP + 9); ax.set_aspect("equal"); ax.grid(alpha=0.15)
ax.set_title(f"A. Front view, closed (crank {th0:.2f} deg from vertical)", fontsize=9)

# B kinematic skeleton
ax = fig.add_subplot(gs[0, 1])
for th, col, lab in [(th0, "k", "closed"), (th_rel, "g", "release"), (OPEN_DEG, "#999999", "open")]:
    a, b2 = P1(th), P2(th)
    ax.plot([G[0], a[0]], [G[1], a[1]], "-", color=col, lw=1.5)
    ax.plot([I[0], b2[0]], [I[1], b2[1]], "-", color=col, lw=1.5)
    ax.plot([a[0], b2[0]], [a[1], b2[1]], "-", color=col, lw=3)
    ax.plot([a[0], a[0] + LIP_IN], [a[1] + LIP_BOT, a[1] + LIP_BOT], "-", color=col, lw=1)
    ax.plot([a[0], a[0]], [a[1], a[1] + LIP_BOT], ":", color=col, lw=0.8)
    ax.text(a[0] + LIP_IN + 0.5, a[1] + LIP_BOT, lab, color=col, fontsize=7)
ax.plot([G[0], I[0]], [G[1], I[1]], "r-", lw=3)
ax.text(I[0] + 0.5, I[1] + 1.2, "ground link (bracket)", color="r", fontsize=7)
for nm, c in [("G", G), ("I", I)]:
    ax.plot(*c, "ko"); ax.text(c[0] - 2.5, c[1] + 0.5, nm, fontsize=8)
pc, qc = P1(th0), P2(th0)
ax.text(pc[0] + 0.6, pc[1], "P1", fontsize=8); ax.text(qc[0] - 3.2, qc[1], "P2", fontsize=8)
ax.text(-33, -42, "G-P1 = I-P2 = 24 (cranks)\nG-I = P1-P2 = 11.31 at 135 deg (ground and finger)\n"
        f"Finger stays parallel; links never line up\nwith G-I (margin {sing_margin:.0f} deg).\n"
        f"Crank: {th0:.2f} closed, {th_rel:.2f} release, {OPEN_DEG:.0f} open\n(deg from vertical, + towards the centre)",
        fontsize=7.5)
ax.set_xlim(-34, 4); ax.set_ylim(-48, 14); ax.set_aspect("equal"); ax.grid(alpha=0.2)
ax.set_title("B. Left-side linkage skeleton (closed / release / open)", fontsize=9)

# C side view layers
ax = fig.add_subplot(gs[0, 2])
ax.add_patch(plt.Rectangle((-h, Z_TOP), MOUNT, 3, fc="#cccccc", ec="k", lw=0.6))
for (y0, y1), z0, z1, col, lab in [(Y_FRONT, -6, Z_TOP, "#dddddd", "front plate 3"), (Y_IDLE, I[1] - 30, I[1] + 3, "#64b5cd", "idle links 3"),
                                   (Y_PAD, p1c[1] + LIP_BOT, p1c[1] + 11, "#4c72b0", "fingers 6"),
                                   (Y_CRANK, -30, 3, "#8172b2", "cranks 3"), (Y_GEAR, -rf - m, rf + m, "#dd8452", "gears 8"),
                                   (Y_PLATE, -14, Z_TOP, "#dddddd", "bracket 3")]:
    ax.add_patch(plt.Rectangle((y0, z0), y1 - y0, z1 - z0, fc=col, ec="k", lw=0.5, alpha=0.75))
    ax.text((y0 + y1) / 2, z0 - 2.5, lab, rotation=90, fontsize=6.5, ha="center", va="top")
ax.add_patch(plt.Rectangle((Y_GEAR[0], P_pin[1] - rp - m), Y_GEAR[1] - Y_GEAR[0], 2 * (rp + m), fc="#c44e52", ec="k", lw=0.5))
ax.add_patch(plt.Rectangle((Y_SERVO[0], P_pin[1] - SERVO["W"] / 2), Y_SERVO[1] - Y_SERVO[0], SERVO["W"], fc="#555555", ec="k", alpha=0.6))
ax.text(Y_SERVO[0] + 3, P_pin[1], "MG996R", color="w", fontsize=7, va="center")
ax.add_patch(plt.Circle((0, bead_z), BEAD_D / 2, fc="#55a868", ec="k"))
ax.plot([0, 0], [bead_z - BEAD_D / 2, -80], color="#2a7a3a", lw=1.5)
dim(ax, (-h, Z_TOP + 3), (h, Z_TOP + 3), 3, "40 (mount)")
ax.text(-19, -78, "y = 0: mount centre line (bead and thread)", fontsize=7)
ax.set_xlim(-22, 60); ax.set_ylim(-82, Z_TOP + 9); ax.set_aspect("equal"); ax.grid(alpha=0.15)
ax.set_xlabel("y"); ax.set_title("C. Side view: layers along the pin axis", fontsize=9)

# D part sketches: finger, crank, idle link
ax = fig.add_subplot(gs[1, 0])
ax.add_patch(plt.Polygon(PAD, fc="#c6d4ea", ec="k"))
for c in [(0, 0), DGI]:
    ax.add_patch(plt.Circle(c, 1.5, fc="white", ec="k"))
for x, z in PAD:
    ax.plot(x, z, "ko", ms=2)
    ax.text(x + 0.3, z + 0.4, f"({x:g}, {z:g})", fontsize=6)
ax.text(0.6, 0.6, "P1", fontsize=7); ax.text(DGI[0] + 0.6, DGI[1] + 0.6, "P2", fontsize=7)
ax.add_patch(plt.Circle((-p1c[0] + 0, bead_z - p1c[1]), BEAD_D / 2, fc="none", ec="#55a868", ls="--"))
ax.text(-12, -27, "Left finger, origin at P1, +x to the centre; 6 thick.\nPins dia 3 at P1 and P2 (11.31 apart at 135 deg).\n"
        "Lip 3.5 tall with a 0.8 mm lead-in; pocket wall at x = 1.\nRight finger = mirror.", fontsize=7)
ax.set_xlim(-13, 10); ax.set_ylim(-29, 13); ax.set_aspect("equal"); ax.grid(alpha=0.2)
ax.set_title("D. Finger sketch", fontsize=9)

ax = fig.add_subplot(gs[1, 1])
ax.add_patch(plt.Polygon(link_poly((0, 0), (0, -L), 5), fc="#d6cfe8", ec="k"))
ax.add_patch(plt.Polygon(link_poly((14, 0), (14, -L), 5), fc="#cfe8ef", ec="k"))
for c in [(0, 0), (0, -L), (14, 0), (14, -L)]:
    ax.add_patch(plt.Circle(c, 1.5, fc="white", ec="k"))
dim(ax, (0, 0), (0, -L), -6, "24", horiz=False)
dim(ax, (14, 0), (14, -L), 5, "24", horiz=False)
ax.text(-6, 4, "Crank (3 thick)\nfixed to gear A/B hub", fontsize=7)
ax.text(10, 4, "Idle link (3 thick)", fontsize=7)
ax.text(-7, -32, "Both: width 5, R2.5 ends, holes dia 3 at 24 centres.\n"
        "Crank is bolted/pinned to its gear (one rigid body in Motion Design).", fontsize=7)
ax.set_xlim(-10, 24); ax.set_ylim(-36, 9); ax.set_aspect("equal"); ax.grid(alpha=0.2)
ax.set_title("E. Crank and idle link", fontsize=9)

ax = fig.add_subplot(gs[1, 2])
ax.add_patch(plt.Rectangle((-h, -14), MOUNT, Z_TOP + 14, fc="#eeeeee", ec="k"))
for c, r in [(G, 1.5), ((-G[0], G[1]), 1.5), (I, 1.5), ((-I[0], I[1]), 1.5), (P_pin, 4.0)]:
    ax.add_patch(plt.Circle(c, r, fc="white", ec="k"))
dim(ax, (-h, -14), (h, -14), -4, "40")
dim(ax, (h, -14), (h, Z_TOP), 3, f"{Z_TOP + 14:.1f}", horiz=False)
dim(ax, G, (-G[0], G[1]), -4, "18 (gear pins)")
dim(ax, I, (-I[0], I[1]), 3.5, "34 (idle pins)")
dim(ax, (-h, -14), (-h, 0), -3, "14", horiz=False)
dim(ax, (-h, 0), (-h, I[1]), -6.5, "8", horiz=False)
dim(ax, (-h, 0), (-h, P_pin[1]), -10, f"{P_pin[1]:.2f}", horiz=False)
ax.text(P_pin[0] + 4.5, P_pin[1] + 1, "dia 8 servo shaft\nat x = -10", fontsize=7)
ax.text(-h, -24, "Bracket plate 3 thick; the front plate has the same\npin holes (no servo hole) "
        "and is 6 shorter at the bottom.\nPin holes dia 3. Adapter 40 x 40 x 3 on top.", fontsize=7)
ax.set_xlim(-34, 30); ax.set_ylim(-30, Z_TOP + 6); ax.set_aspect("equal"); ax.grid(alpha=0.15)
ax.set_title("F. Bracket plate (and front plate)", fontsize=9)

fig.suptitle("Parallelogram gripper for the 40 x 40 mount: reference sketches (mm, example values)", fontsize=12)
fig.tight_layout()
fig.savefig(OUT / "gripper_sheet.png", dpi=130)
plt.close(fig)

# ---------------- curves ----------------
servo = [(th0 - t) * ratio for t in ths]
fig, ax = plt.subplots(1, 2, figsize=(12, 4.5))
ax[0].plot(servo, gaps, "b-")
ax[0].axhline(BEAD_D + 1, color="g", ls="--", lw=0.8); ax[0].text(1, BEAD_D + 1.6, "release (bead + 1)", color="g", fontsize=8)
ax[0].axhline(BEAD_D, color="k", ls=":", lw=0.8)
ax[0].set_xlabel("servo angle from closed (deg)"); ax[0].set_ylabel("lip gap (mm)"); ax[0].grid(alpha=0.3)
ax[0].set_title("Fingertip gap vs servo angle")
ax[1].plot(servo, [t / 1000 if t == t else np.nan for t in torq], "r-", label="load factor 2")
ax[1].plot(servo, [t / 2000 if t == t else np.nan for t in torq], "r--", label="1 g (simulation)")
ax[1].axhline(SERVO["stall"], color="k", ls=":", lw=0.8); ax[1].text(1, SERVO["stall"] * 0.93, "MG996R stall 0.92", fontsize=8)
ax[1].set_xlabel("servo angle from closed (deg)"); ax[1].set_ylabel("servo holding torque (N m)")
ax[1].set_ylim(0, 1.0); ax[1].legend(fontsize=8); ax[1].grid(alpha=0.3)
ax[1].set_title("Torque to hold the bead (sharp lip edges, no friction)")
fig.tight_layout()
fig.savefig(OUT / "gripper_curves.png", dpi=140)
plt.close(fig)
print("saved gripper_3d.png, gripper_sheet.png, gripper_curves.png")
