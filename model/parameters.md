# Parameters

Values marked *assumption* are design inputs chosen for the study, not measured data.
Hand-calculation values are produced by [`scripts/parallelogram_gripper.py`](../scripts/parallelogram_gripper.py).

## Drone frame (final design)

| Item | Value |
|---|---|
| Layout | X frame, top and bottom plates joined by truss arms |
| Motor centres | 200 mm from the plate centre |
| Payload mount | 40 x 40 mm block under the bottom plate, on the drone centre line |

## Payload

| Item | Value |
|---|---|
| Mass | 1 kg (*assumption*, design case) |
| Suspension | thread dia 1.5 mm, 150 mm long, with a dia 8 mm bead at the top |
| Hold and release | the gripper lips hold the bead; opening the lips past 8 mm releases it |

## Gripper (parallelogram linkage, pinion driven)

Front view, mm: origin midway between the two gear pivots, x sideways, z up, y along the pins.
Left side listed, right side is the mirror image.

| Item | Value |
|---|---|
| Servo | MG996R class (*assumption*), stall torque 0.92 N m |
| Pinion | m 0.75, z 12, profile shift +0.3, centre (-10, 13.68) |
| Finger gears A and B | m 0.75, z 24, pivots (-9, 0) and (9, 0); gear B turns opposite to gear A |
| Pinion to gear A | working centre distance 13.713 mm, ratio 2 |
| Crank (on gear A) and idle link | 24 mm between pins |
| Idle link pivot | (-17, 8); ground link gear pivot to idle pivot 11.31 mm at 135 deg |
| Finger pins | P1 (crank) and P2 (idle link) 11.31 mm apart; the finger translates without rotating |
| Lip gap | 3 mm closed, 9 mm at release, 28.3 mm fully open |
| Crank angle from vertical | 5.98 deg closed, -1.19 deg at release, -25 deg open |
| Pinion angle | 14.3 deg to release, 62 deg to fully open |
| Layers along y | idle links -6.5..-3.5, fingers -3..3, cranks 3.5..6.5, gears 7..15 |
| Bracket | one piece: top plate 40 x 40 x 3, front plate y -10..-7, rear plate y 15.5..18.5 |
| Depth below the mount | 71.4 mm |

### Holding torque (hand calculation)

| Item | Value |
|---|---|
| Design load | 1 kg x load factor 2 = 19.62 N (*assumption*) |
| Bead contact angle on the lips (closed) | 22 deg from vertical |
| Pinion torque to hold, closed | 0.119 N m at load factor 2, 0.060 N m at 1 g |
| Margin on the servo stall torque | 7.7 at load factor 2 |
| Smallest angle to the toggle (collinear) position | 39 deg |

## Generative frame design study (Functional Generative Design)

Inputs, all *assumptions* except where noted:

| Item | Value |
|---|---|
| Design space | 130 x 130 mm centre + four 44 mm arms to r = 245 mm (450 mm motor to motor); 10 mm plate in the final run |
| Preserved regions | motor pads, leg sockets, flight-controller pad (clamped), payload mount strips |
| Material | Al 6061-T6, yield 276 MPa; stress limit 138 MPa (factor 2) |
| Objective | minimise mass while respecting the constraints |
| Manufacturing | extrusion along Z, symmetry about the XZ and YZ planes |

| Load case | Loads |
|---|---|
| LC1 hover, loaded | 6.13 N per motor, 9.81 N at the payload mount |
| LC2 full throttle x 1.5 | 18.39 N per motor, 29.43 N at the payload mount |
| LC3 flat landing | 18.75 N per leg socket |
| LC4 one-leg landing | 75 N on one leg socket |

| Constraint | Case | Limit |
|---|---|---|
| Motor pad displacement | LC2 | 1.0 mm |
| Payload mount displacement | LC2 | 0.1 mm |
| Leg socket displacement | LC4 | 1.5 mm |
| von Mises stress | all | 138 MPa |
