# Forearm roll joint for the SO-101 (mockup)

Splits the forearm and adds a seventh STS3215 that rolls the wrist about the forearm's long axis.
The arm goes from 5 to 6 degrees of freedom plus gripper, so the gripper pose is no longer
constrained. This is a **design mockup: not printed, not load tested**.

![Forearm roll](media/forearm_roll.png)

## Geometry

Coordinates are those of `STEP/SO101/Under_arm_SO101.step`.

| Constraint | Value |
| --- | --- |
| Elbow axis to wrist-flex axis | 134.9 mm along, 5.2 mm across (unchanged) |
| Roll axis | through the wrist centre, so forearm roll, wrist flex and wrist roll meet in one point |
| Roll servo output axis to servo case centre | 12.5 mm, case hangs sideways |
| Horn face / idler face | 88.4 mm / 52.0 mm from the elbow axis |
| Roll range | ±90° (first contact at about ±95°) |

- `Forearm_Elbow_Side_SO101`: stock elbow fork, a web, and a cradle holding the servo case.
- `Forearm_Wrist_Side_SO101`: stock wrist tongue with a bracket that holds the horn **and** the idler
  on the back of the servo, 36.4 mm apart, so bending load does not hang on the horn alone.
- `Motor_holder_SO101_Wrist` and every other part stay stock.

## Assembly order

1. Slide the bracket over the roll servo and fix it with 4 screws at the horn and 4 at the idler.
   Do this first: the web covers the idler screws later.
2. Slide servo and bracket sideways into the cradle and fix the case with 2 screws at each end.
3. Fit the wrist servo and the stock motor holder as usual.

Bus connectors sit behind the roll servo; the cables leave through the notch on top.
Leave slack for ±90° in the cable to the wrist servo.

## Rebuild

```bash
uv run --with build123d --with trimesh python forearm_roll.py
uv run --with trimesh --with numpy python build_mjcf.py
```

`so101_forearm_roll.xml` is the MuJoCo model with the extra `forearm_roll` joint and actuator.
