# Forearm roll joint for the SO-101

Adds a seventh STS3215 that rolls the wrist about the forearm axis: 6 DoF plus gripper.
Elbow and wrist positions stay stock. **Mockup: not printed or load tested yet.**

![Forearm roll](media/forearm_roll.png)

| | |
| --- | --- |
| Roll range | ±90° (contact at about ±96°) |
| Elbow fold | 90° like stock, down to 81° when rolled |
| Extra hardware | 1× STS3215 |

![Parts](media/parts.png)

## Printing

Print both files in `stl/` as they load. The wrist side needs support only under the lower edge of
the rear plate. Replaces `Under_arm_SO101`; all other parts stay stock.

![Print orientation](media/print_orientation.png)

## Assembly

1. Screw the wrist side to the roll servo, 4 screws at the horn and 4 at the idler.
2. Slide both sideways into the elbow side and fix the servo with 2 screws at each end.
3. Fit the wrist servo and motor holder as usual. Leave cable slack for ±90°.

## Estimated strength

Simulated peak stress in MPa for solid PLA; infill, layer adhesion and fatigue are not included.

| Load | Stock forearm | Elbow side | Wrist side |
| --- | --- | --- | --- |
| 10 N down at the fingertip | 6 | 7 | 6 |
| 10 N sideways at the fingertip | 7 | 9 | 9 |
| 3 Nm about the roll axis | 18 | 12 | 11 |

## Rebuild

```bash
uv run --with build123d==0.15.0 --with trimesh python forearm_roll.py
uv run --with trimesh --with numpy python build_mjcf.py
```

`so101_forearm_roll.xml` is the MuJoCo model; it uses the meshes in `assets/`.
