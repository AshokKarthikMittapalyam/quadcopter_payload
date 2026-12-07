# Purpose: top-view setup sheet for a generative design (topology optimisation) study of the
#          quadcopter frame plate: design space, preserved regions, load and restraint points.
# All values are assumptions (450 mm motor-to-motor, 10 inch props, 1.5 kg drone, 1 kg payload).
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle

OUT = Path(__file__).resolve().parents[1] / "cad" / "concept"

g = 9.81
diag = 450.0
r_motor = diag / 2
prop_d = 254.0
m_drone, m_pay = 1.5, 1.0
hub = 65.0            # half side of the central design square
arm_w = 44.0
arm_r = r_motor + 20
r_leg = 140.0
motors = [(r_motor * math.cos(math.radians(a)), r_motor * math.sin(math.radians(a))) for a in (45, 135, 225, 315)]
legs = [(r_leg * math.cos(math.radians(a)), r_leg * math.sin(math.radians(a))) for a in (45, 135, 225, 315)]

# load cases
T_hover = (m_drone + m_pay) * g / 4
tw = 2.0                                   # thrust-to-weight at full throttle (assumption)
T_max = tw * (m_drone + m_pay) * g / 4
sf = 1.5
landing_total = 75.0                       # peak spring force from system_calcs.py (1 m/s touchdown)
cases = {
    "LC1 hover loaded": {"thrust_per_motor_N": round(T_hover, 2), "payload_at_latch_N": round(m_pay * g, 2)},
    "LC2 full throttle x1.5": {"thrust_per_motor_N": round(T_max * sf, 2), "payload_at_latch_N": round(m_pay * g * 2 * sf, 2)},
    "LC3 flat landing": {"per_leg_N": landing_total / 4},
    "LC4 one-leg landing": {"one_leg_N": landing_total},
}
(Path(__file__).parent / "frame_gd_loads.json").write_text(json.dumps(cases, indent=2))
for k, v in cases.items():
    print(k, v)


def arm_poly(a_deg):
    a = math.radians(a_deg)
    ux, uy = math.cos(a), math.sin(a)
    nx, ny = -uy, ux
    w = arm_w / 2
    return [(nx * w, ny * w), (ux * arm_r + nx * w, uy * arm_r + ny * w),
            (ux * arm_r - nx * w, uy * arm_r - ny * w), (-nx * w, -ny * w)]


fig, ax = plt.subplots(figsize=(11, 11))
for (mx, my) in motors:
    ax.add_patch(Circle((mx, my), prop_d / 2, fc="none", ec="#bbbbbb", ls="--", lw=0.8))
for a in (45, 135, 225, 315):
    ax.add_patch(Polygon(arm_poly(a), fc="#cfe2f3", ec="#3d85c6", lw=1))
ax.add_patch(Rectangle((-hub, -hub), 2 * hub, 2 * hub, fc="#cfe2f3", ec="#3d85c6", lw=1))

# preserved regions (red)
for (mx, my) in motors:
    ax.add_patch(Circle((mx, my), 17, fc="#e06666", ec="k", lw=0.6))
    for dx, dy in [(8, 0), (-8, 0), (0, 9.5), (0, -9.5)]:
        ax.add_patch(Circle((mx + dx, my + dy), 1.6, fc="white", ec="k", lw=0.4))
for (lx, ly) in legs:
    ax.add_patch(Circle((lx, ly), 9, fc="#e06666", ec="k", lw=0.6))
ax.add_patch(Rectangle((-21, -21), 42, 42, fc="#e06666", ec="k", lw=0.6))
for dx in (-15.25, 15.25):
    for dy in (-15.25, 15.25):
        ax.add_patch(Circle((dx, dy), 1.6, fc="white", ec="k", lw=0.4))
ax.add_patch(Rectangle((-38, -55), 76, 14, fc="#e06666", ec="k", lw=0.6, alpha=0.8))
ax.add_patch(Rectangle((-38, 41), 76, 14, fc="#e06666", ec="k", lw=0.6, alpha=0.8))
for x in (-50, 50):
    ax.add_patch(Rectangle((x - 2, -25), 4, 50, fc="white", ec="k", lw=0.6))

# labels
ax.annotate("motor pad dia 34, 16 x 19 M3 pattern\nload: thrust (LC1, LC2)", motors[0], (90, 255),
            arrowprops=dict(arrowstyle="->"), fontsize=8)
ax.annotate("leg socket dia 18 at r = 140\nload: landing (LC3, LC4)", legs[3], (120, -60),
            arrowprops=dict(arrowstyle="->"), fontsize=8)
ax.annotate("flight controller stack\n30.5 x 30.5 M3", (0, 0), (-250, 40), arrowprops=dict(arrowstyle="->"), fontsize=8)
ax.annotate("latch bracket flange strips (76 wide)\nunder the CG, load: payload", (0, -48), (-250, -110),
            arrowprops=dict(arrowstyle="->"), fontsize=8)
ax.annotate("battery strap slots (keep-out)", (50, 0), (90, 30), arrowprops=dict(arrowstyle="->"), fontsize=8)
ax.annotate("10 inch prop disc", (motors[1][0] - 90, motors[1][1] + 90), (-300, 290),
            arrowprops=dict(arrowstyle="->"), fontsize=8, color="#888888")
ax.plot([motors[2][0], motors[0][0]], [motors[2][1], motors[0][1]], "k:", lw=0.6)
ax.text(-20, -10, "450 motor to motor", rotation=45, fontsize=8, ha="center")

txt = ("Design space (blue): 130 x 130 centre + four 44 wide arms to r = 245, plate 5 thick (final run: 10 thick)\n"
       "Preserved (red): motor pads, leg sockets, FC stack, latch flange strips\n"
       f"LC1 hover: {T_hover:.2f} N up per motor, {m_pay*g:.1f} N down at latch\n"
       f"LC2 full throttle (T/W {tw:.0f}) x {sf}: {T_max*sf:.1f} N per motor, {m_pay*g*2*sf:.1f} N at latch\n"
       f"LC3 flat landing: {landing_total/4:.2f} N up per leg     LC4 one leg: {landing_total:.0f} N\n"
       "Restraint: inertia relief (free-flying body), or fix the FC stack for LC1/LC2 and the legs for LC3/LC4")
ax.text(-330, -330, txt, fontsize=8.5, va="bottom", family="monospace",
        bbox=dict(fc="white", ec="#999999"))
ax.set_xlim(-340, 340); ax.set_ylim(-340, 340); ax.set_aspect("equal")
ax.set_title("Quadcopter frame plate: generative design setup (top view, mm, assumptions)")
ax.grid(alpha=0.2)
fig.tight_layout()
fig.savefig(OUT / "frame_gd_setup.png", dpi=150)
print("saved", OUT / "frame_gd_setup.png")
