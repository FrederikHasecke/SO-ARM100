# Upper arm roll joint for the SO-101

Adds an STS3215 that rolls the elbow about the upper arm: 6 DoF plus gripper.
Shoulder and elbow positions stay stock. **Mockup: not printed or load tested yet.**

![Upper arm roll](media/upper_arm_roll.png)

| | |
| --- | --- |
| Roll range | ±90° (contact at -112° and +97°) |
| Elbow fold, stock 84° | 82° at roll 0, 74-84° at negative roll, 36-62° from +15° roll |
| Shoulder lift, elbow extension | like stock |
| Extra hardware | 1× STS3215 |

At positive roll the forearm folds onto the servo cradle. Set the elbow limit by roll angle in software.

![Parts](media/parts.png)

## Printing

Print both files in `stl/` as they load. The shoulder side needs support inside the servo pocket.
Replaces `Upper_arm_SO101`; all other parts stay stock.

![Print orientation](media/print_orientation.png)

## Assembly

1. Screw the elbow side to the roll servo, 4 screws at the horn and 4 at the idler. Fit the elbow servo afterwards.
2. Plug in both cables and lead them out through the opening in the shoulder side.
3. Slide servo and elbow side into the shoulder side and fix the servo with 2 screws at each end.
4. Clip the elbow cable in with 70 mm between the two clips next to the joint. Check it by hand over ±90°.

## Estimated strength

Simulated peak stress in MPa for solid PLA; infill, layer adhesion and fatigue are not included.

| Load | Stock upper arm | Shoulder side | Elbow side |
| --- | --- | --- | --- |
| 10 N down at the fingertip | 3 | 7 | 6 |
| 10 N sideways at the fingertip | 2 | 12 | 8 |
| 3 Nm about the arm axis | 4 | 11 | 5 |

## Rebuild

```bash
uv run --with build123d==0.15.0 --with trimesh python upper_arm_roll.py
uv run --with trimesh --with numpy python build_mjcf.py
```

`so101_upper_arm_roll.xml` is the MuJoCo model; it uses the meshes in `assets/`.
