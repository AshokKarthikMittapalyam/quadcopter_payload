# Simulation Plan (3DEXPERIENCE CATIA Motion Design)

Each phase is a working model before the next one starts. Values are in
[`parameters.md`](parameters.md).

## Phase 1: gripper hold and release (built)

The drone is held fixed; the servo pinion opens the gripper and the payload drops.

### Bodies

| Body | Content |
|---|---|
| Ground | drone frame parts |
| Bracket | one-piece bracket, fixed to the frame |
| Pinion | servo pinion |
| Gear A + crank, gear B + crank | finger gears with their cranks |
| Finger L, finger R | parallel fingers with the lips |
| Idle link L, idle link R | |
| Payload | bead + thread + package as one rigid body, mass 1 kg (mass override), no joint (free) |

### Joints

| Joint | Bodies | Type | Constraints removed |
|---|---|---|---|
| Fix.12 | bracket | Fix | 6 |
| Revolute.1 | bracket - pinion | Revolute (driven) | 5 |
| Revolute.14 | bracket - gear A | Revolute | 5 |
| Revolute.28 | bracket - gear B | Revolute | 5 |
| Revolute.19, Revolute.21 | finger - crank (pin P1), each side | Revolute | 2 x 5 |
| Cylindrical.23, Cylindrical.26 | finger - idle link (pin P2), each side | Cylindrical | 2 x 4 |
| Spherical.24, Spherical.25 | bracket - idle link, each side | Spherical | 2 x 3 |
| Gear.27 | Revolute.1 - Revolute.14 | Gear, ratio 2 | 1 |
| Gear.29 | Revolute.14 - Revolute.28 | Gear, ratio 1, opposite | 1 |

Seven moving mechanism bodies have 42 degrees of freedom; the joints remove 41, leaving one,
taken by the pinion driver. Revolutes at all four pins of a parallelogram lock the
along-pin direction twice in each closed loop; the first build failed with a 1 mm
inconsistency along a pin axis. One revolute, one cylindrical and one spherical joint per
loop remove the redundancy.

### Payload contact

3D Contact between the payload body and the two fingers (2 contact pairs), mesh-based.
Settings used: restitution coefficient 0.6, sliding friction 0.2, stiffness scaling 1,
mesh density 73.

### Driver

Joint Driver.1 on Revolute.1, Step function: 0 deg until 2 s, then to -30 deg at 3 s
(release is expected at about 14.3 deg of pinion rotation). Analysis duration 5 s, gravity on.

### Outputs to export

- Pinion joint torque (holding torque; hand calculation 0.060 N m at 1 g)
- Payload position and velocity in z (release time)
- Payload-finger contact force (about 9.8 N total while holding)
- Finger and gear angles

## Phase 2: payload impact on the ground (next)

- Ground plate 500 x 500 x 20 mm, fixed, top face 500 mm below the package (*assumption*).
- Separate 3D Contact: payload - ground.
- Free-fall check: impact about 0.32 s after release at about 3.13 m/s.
- Sensitivity study on the ground contact restitution (0.1, 0.3, 0.5); output the peak
  contact force, peak payload deceleration and rebound height.
- Small output step (0.2 ms or less) to resolve the impact.

## Phase 3: hover and release

- Frame free (6 degrees of freedom) with four thrust forces at the motor centres.
- Release the payload in hover; record the drone's climb, pitch and roll response.

## Phase 4: landing

- Landing legs with spring-damper elements and foot-ground contact, flat and 10 degree
  slope; record leg forces and frame acceleration.
