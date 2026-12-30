# Forearm roll joint for the SO-101 (mockup)

Splits the forearm and adds a seventh STS3215 that rolls the wrist about the forearm's long axis.
The arm goes from 5 to 6 degrees of freedom plus gripper, so the gripper pose is no longer
constrained. This is a **design mockup: not printed; strength is only estimated by simulation**.

![Forearm roll](media/forearm_roll.png)

## Geometry

Coordinates are those of `STEP/SO101/Under_arm_SO101.step`.

| Constraint | Value |
| --- | --- |
| Elbow axis to wrist-flex axis | 134.9 mm along, 5.2 mm across (unchanged) |
| Roll axis | through the wrist centre, so forearm roll, wrist flex and wrist roll meet in one point |
| Roll servo output axis to servo case centre | 12.5 mm, case hangs sideways |
| Horn face / idler face | 88.4 mm / 52.0 mm from the elbow axis |
| Roll range | ±90° (first contact at about ±96°) |
| Elbow fold before contact | 90° at roll 0 like stock, 81° at roll +45°, 84° at roll +90° |

![Parts](media/parts.png)

- `Forearm_Elbow_Side_SO101`: stock elbow fork flowing into an off-centre cradle for the servo case.
- `Forearm_Wrist_Side_SO101`: stock wrist-servo tray with a yoke that holds the horn **and** the idler
  on the back of the servo, 36.4 mm apart, so bending load does not hang on the horn alone.
- `Motor_holder_SO101_Wrist` and every other part stay stock.

## Printing

![Print orientation](media/print_orientation.png)

- Wrist side: lay the +Y side (tray floor and flat side of the bridge) on the bed. The bridge is
  wedge-shaped with 45° flanks, and the screw holes have their teardrop roof on the opposite side.
  Only the lower edge of the idler plate, 6 mm wide and about 5.5 mm above the bed, needs support.
- Elbow side: +Y side down as well, like the stock forearm.

## Assembly order

1. Slide the bracket over the roll servo and fix it with 4 screws at the horn and 4 at the idler.
   Do this first: the web covers the idler screws later.
2. Slide servo and bracket sideways into the cradle and fix the case with 2 screws at each end.
3. Fit the wrist servo and the stock motor holder as usual.

Bus connectors sit behind the roll servo; the cables leave through the opening underneath,
in line with the stock cable clip.
Leave slack for ±90° in the cable to the wrist servo.

## Estimated strength

Linear finite-element estimate, solid PLA (E = 2300 MPa), peak von Mises stress in MPa:

| Load | Stock forearm | Elbow side | Wrist side |
| --- | --- | --- | --- |
| 10 N down at the fingertip | 6 | 7 | 6 |
| 10 N sideways at the fingertip | 7 | 9 | 9 |
| 3 Nm about the roll axis | 18 | 12 | 11 |

Infill, layer adhesion, screws and fatigue are not modelled, and the area within 3 mm of the
horn faces is left out.

## Rebuild

```bash
uv run --with build123d==0.15.0 --with trimesh python forearm_roll.py
uv run --with trimesh --with numpy python build_mjcf.py
```

`so101_forearm_roll.xml` is the MuJoCo model with the extra `forearm_roll` joint and actuator.
