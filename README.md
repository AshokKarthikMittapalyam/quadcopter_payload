# Quadcopter Payload Deployment: Generative Frame Design and Gripper Multibody Model

A rescue quadcopter that carries a 1 kg payload on a thread and drops it with a servo-driven
gripper. The project has two parts:

1. **Frame**: a generative design (topology optimisation) study of the frame plate in
   3DEXPERIENCE Functional Generative Design, followed by my own X-frame design.
2. **Payload release mechanism**: a pinion-driven parallelogram gripper, designed in CATIA
   and simulated in 3DEXPERIENCE CATIA Motion Design (Simpack solver).

The idea grows out of my B.E. project, a quadcopter for forest-fire identification and rescue.

| Part | Status |
|---|---|
| Frame generative design study | run and validated (results below) |
| Final frame | designed in CATIA |
| Gripper design, hand calculation, drawings | done |
| Motion Design model, hold and release | built and solved; exported results to follow |
| Payload impact on the ground, hover release, landing | planned ([simulation plan](model/SIM_PLAN.md)) |

## 1. Frame

### Generative design study

![Generative design setup](cad/concept/frame_gd_setup.png)

- **Design space:** a 130 x 130 mm centre with four 44 mm arms out to the motor pads at
  450 mm motor to motor, as a 10 mm plate in the final run.
- **Preserved regions:** motor pads, leg sockets, the flight-controller pad (clamped) and the
  payload mount.
- **Material:** Al 6061-T6, stress limit 138 MPa (a factor of 2 on the 276 MPa yield).
- **Objective:** minimise mass while respecting the constraints, with extrusion along Z and
  symmetry about both vertical planes.
- **Load cases:** hover, full throttle x 1.5, flat landing and one-leg landing
  ([loads and limits](model/parameters.md#generative-frame-design-study-functional-generative-design)).

Optimisation result (full 10 mm plate against the optimised frame):

| Constraint | Case | Full plate | Optimised | Limit | Status |
|---|---|---|---|---|---|
| Mass | - | 0.737 kg | **0.351 kg** | minimise | |
| Motor pad displacement | LC2 full throttle | 0.879 mm | 0.999 mm | 1.0 mm | met (sets the mass) |
| Leg socket displacement | LC4 one-leg landing | 0.715 mm | 0.799 mm | 1.5 mm | met |
| Payload mount displacement | LC2 | 0.016 mm | 0.018 mm | 0.1 mm | met |
| Stress | LC1 hover | 11.9 MPa | 51.7 MPa | 138 MPa | met |
| Stress | LC2 full throttle | 35.7 MPa | **155 MPa** | 138 MPa | 12 % over |
| Stress | LC3 flat landing | 29.4 MPa | 26.8 MPa | 138 MPa | met |
| Stress | LC4 one-leg landing | 139 MPa | 106 MPa | 138 MPa | met |

Concept validation of the smoothed shape under full throttle (LC2) showed a peak
displacement of 1.46 mm at one motor pad (the other pads about 1.0 to 1.1 mm) and a local
stress peak of about 600 MPa at the thin neck where an arm meets its motor pad, so the
smoothed concept failed both limits at those necks.

**What I took from it:** the motor-pad stiffness drives the frame mass, and the arm-to-pad
junction needs a minimum width. I used that in my own frame instead of rebuilding the
optimised shape.

### Final frame

An X frame with top and bottom plates joined by truss arms, motor centres 200 mm from the
plate centre, and a 40 x 40 mm mount block under the bottom plate for the release mechanism.

## 2. Payload release gripper

The payload hangs on a 1.5 mm thread with an 8 mm bead at the top. Two parallel fingers hold
the bead on their lips, 3 mm apart. A servo pinion turns two meshing finger gears in opposite
directions. Each gear carries a crank, and the crank and an idle link of equal length form a
parallelogram, so the fingers move apart without rotating. Once the lip gap passes the
bead size, the payload drops.

![Gripper closed, at release and open](cad/concept/gripper_3d.png)

| Item | Value |
|---|---|
| Gears | m 0.75; pinion z 12 (profile shift +0.3), finger gears z 24, ratio 2 |
| Linkage | crank and idle link 24 mm, ground link at 135 deg (39 deg from the toggle position) |
| Lip gap | 3 mm closed, 9 mm at release, 28.3 mm open |
| Pinion travel | 14.3 deg to release, 62 deg to fully open |
| Holding torque at the pinion (hand calculation) | 0.060 N m at 1 g, 0.119 N m at load factor 2 |
| Servo | MG996R class, stall 0.92 N m (margin 7.7 at load factor 2) |
| Size | 40 x 40 mm footprint, 71.4 mm below the mount |

![Lip gap and holding torque against pinion angle](cad/concept/gripper_curves.png)

### Drawings

- [Design sheets (PDF, 9 sheets)](cad/design_sheets/gripper_design_sheets.pdf): bill of
  materials, assembly positions, bracket, gears and cranks, pinion, fingers, idle links and
  pins, Motion Design joint table, hand calculation.
- Gear details: [gear A](cad/concept/gear_A_detail.png),
  [pinion](cad/concept/gear_pinion_detail.png), [mesh check](cad/concept/gear_mesh_check.png),
  [CATIA steps](cad/concept/gear_catia_steps.png).
- Plate checks with clearances over the full motion: [rear plate](cad/assembly_steps/rear_plate_check.png),
  [front plate](cad/assembly_steps/front_plate_check.png).
- [Assembly sequence](cad/assembly_steps/assembly_overview.png), steps 1 to 10 in
  [`cad/assembly_steps/`](cad/assembly_steps/).

![Full assembly](cad/assembly_steps/full_assembly_drawing.png)

![Exploded view](cad/assembly_steps/exploded_view.png)

## 3. Motion Design model

| Item | Setup |
|---|---|
| Fixed | drone frame (ground) and bracket |
| Moving bodies | pinion, gear A + crank, gear B + crank, two fingers, two idle links; payload (bead + thread + package, 1 kg) |
| Joints per finger loop | revolute (finger - crank), cylindrical (finger - idle link), spherical (idle link - bracket) |
| Gear coupling | Gear joints pinion - gear A (ratio 2) and gear A - gear B (ratio 1, opposite) |
| Degrees of freedom | 42 - 41 = 1, taken by the pinion driver |
| Payload | free body, held only by 3D Contact with the two fingers |
| Driver | pinion 0 deg until 2 s, then to -30 deg at 3 s |

The first build used revolute joints at all four pins of each parallelogram and failed: a
closed planar loop of revolutes locks the along-pin direction more than once, and a 1 mm
mismatch along a pin axis could not be resolved. Replacing them with one revolute, one
cylindrical and one spherical joint per loop removed the redundant constraints.

Full joint list and settings: [`model/SIM_PLAN.md`](model/SIM_PLAN.md).

## 4. Results

The hold-and-release model is built and solved. The exported plots (holding torque, contact
force, payload release time) will be added here.

## Next

- Payload impact on a ground plate, with a sensitivity study on the contact restitution.
- Hover and release with thrust forces on a free frame.
- Landing with sprung legs on flat and sloped ground.

## Files

| Path | Content |
|---|---|
| [`Deploy_Mechanism.3dxml`](simulation/3dxml/Deploy_Mechanism.3dxml) | Gripper release mechanism: assembly and Motion Design model |
| [`sim_quad_frame_generative_design.3dxml`](https://github.com/AshokKarthikMittapalyam/quadcopter_payload/releases/latest) | Frame generative design study (107 MB, attached to the latest release because of GitHub's 100 MB file limit) |
| [`model/parameters.md`](model/parameters.md) | All parameters and assumptions |
| [`model/SIM_PLAN.md`](model/SIM_PLAN.md) | Motion Design model and the simulation phases |
| [`cad/concept/`](cad/concept/) | Gripper and gear drawings, generative design setup |
| [`cad/design_sheets/`](cad/design_sheets/) | Gripper design sheets (PDF and PNG) |
| [`cad/assembly_steps/`](cad/assembly_steps/) | Plate checks, assembly steps, full assembly and exploded view |
| [`scripts/`](scripts/) | Python scripts that compute the geometry and hand calculation and draw every image |
| [`DESIGN_BRIEF.md`](DESIGN_BRIEF.md) | Starting brief |

To regenerate the images: `python scripts/front_plate_full_assembly.py` (it also runs the
gripper and assembly-step scripts), `python scripts/gear_detail_sheets.py`,
`python scripts/gripper_design_sheets.py` and `python scripts/frame_gd_setup.py`
(Python 3 with matplotlib and numpy).

### Opening the 3DXML files

3DXML is Dassault Systèmes' lightweight 3D format. Free ways to open it:

- [3D XML Player](https://www.3ds.com/products/catia/3d-xml) (Windows, free from Dassault Systèmes)
- [Innerscene 3DXML viewer](https://www.innerscene.com/tools/3dxml-viewer), in the browser, no install
- [GLC_Player](https://glc-player.net/) (Windows, macOS, Linux)

## Tools

3DEXPERIENCE Functional Generative Design, CATIA (part and assembly design), CATIA Motion
Design on 3DEXPERIENCE with the Simpack solver, Python (matplotlib, numpy).
