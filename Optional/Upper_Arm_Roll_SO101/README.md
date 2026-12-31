# Upper arm roll joint for the SO-101

Adds an STS3215 that rolls the elbow about the upper arm: 6 DoF plus gripper.
Shoulder and elbow positions stay stock. **Mockup: not printed or load tested yet.**

![Upper arm roll](media/upper_arm_roll.png)

| | |
| --- | --- |
| Roll range | ±90° (contact at -112° and +97°) |
| Elbow fold, stock 84° | 82° at roll 0, 74-84° at negative roll, 36-62° from +15° roll |
| Shoulder lift, elbow extension | like stock |
| Extra hardware | 1× STS3215 per arm, [different for leader and follower](#which-servo-to-buy) |

At positive roll the forearm folds onto the servo cradle. Set the elbow limit by roll angle in software.

![Parts](media/parts.png)

## Printing

Print both files in `stl/` as they load. The shoulder side needs support inside the servo pocket, the
elbow side only under the lower edge of the rear plate. Replaces `Upper_arm_SO101`; all other parts stay stock.

![Print orientation](media/print_orientation.png)

## Assembly

1. Screw the elbow side to the roll servo, 4 screws at the horn and 4 at the idler. Fit the elbow servo afterwards.
2. Plug in both cables and lead them out through the opening in the shoulder side.
3. Slide servo and elbow side into the shoulder side and fix the servo with 2 screws at each end.
4. Clip the cables in as shown and leave a loose loop across the roll joint, so that it can turn by ±90°
   without pulling. The 150 mm cable supplied with the servo is long enough.

![Loose cable loop, roll 90° seen from below](media/cable.png)

## Both roll joints

This joint can be combined with the [forearm roll joint](../Forearm_Roll_SO101/README.md): 7 DoF plus gripper, 8 motors. The gripper can then hold its
pose while the elbow moves out of the way. The parts fit together as they are; the arm gets about 100 g heavier
and the elbow folds up to 6° less.

![Same gripper pose, three elbow positions](../Forearm_Roll_SO101/media/both_rolls.png)

## Which servo to buy

The printed parts are the same for both arms, the servo is not. Buy one per arm you extend:

| Arm | Servo for this joint |
| --- | --- |
| Leader | STS3215 7.4 V, **1/191 gear (C044)** |
| Follower, 7.4 V motors | STS3215 7.4 V, 1/345 gear (C001) |
| Follower, 12 V motors | STS3215 12 V, 1/345 gear (C018 or C047) |

The leader is moved by hand, so its gears are chosen by the load on each joint. This joint carries the bent forearm
sideways: at most 0.59 Nm by calculation (0.64 Nm with both roll joints), against 0.52 Nm at the stock elbow, which also
has C044. Do not use 1/147 (C046) here. In the few poses above the elbow's load (forearm straight out to the side) the
leader may sink when you let go; this is not tested yet.

Check the C number before ordering, since all versions look the same and are sold as "STS3215". Match the voltage of
the other motors in that arm: they share one power supply, and 12 V is above the limit of the 7.4 V versions.
Links are in the [parts list](../../README.md#sourcing-parts).

## LeRobot

Use the add-on from the [forearm roll joint](../Forearm_Roll_SO101/README.md#lerobot); it covers both joints. This one is
`upper_arm_roll` with servo ID 8. Two things to watch:

- Calibrate to exactly ±90°. The stops are at -112° and +97°, so using them would shift zero by about 7°.
- LeRobot does not know the smaller elbow range at positive roll. Limit it yourself before running a policy.

## Estimated strength

Simulated peak stress in MPa for solid PLA; infill, layer adhesion and fatigue are not included.

| Load | Stock upper arm | Shoulder side | Elbow side |
| --- | --- | --- | --- |
| 10 N down at the fingertip | 3 | 7 | 6 |
| 10 N sideways at the fingertip | 2 | 12 | 8 |
| 3 Nm about the arm axis | 4 | 10 | 4 |

## Rebuild

```bash
uv run --with build123d==0.15.0 --with trimesh --with fast-simplification python upper_arm_roll.py
uv run --with trimesh --with numpy python build_mjcf.py
```

`so101_upper_arm_roll.xml` is the MuJoCo model; it uses the meshes in `assets/`.
