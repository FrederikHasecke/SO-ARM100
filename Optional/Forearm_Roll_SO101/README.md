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

Print both files in `stl/` as they load. The elbow side needs support inside the servo pocket, the
wrist side only under the lower edge of the rear plate. Replaces `Under_arm_SO101`; all other parts stay stock.

![Print orientation](media/print_orientation.png)

## Assembly

1. Screw the wrist side to the roll servo, 4 screws at the horn and 4 at the idler.
2. Slide both sideways into the elbow side and fix the servo with 2 screws at each end.
3. Fit the wrist servo and motor holder as usual.
4. Clip the cables in as shown and leave a loose loop across the roll joint, so that it can turn by ±90°
   without pulling. The 150 mm cable supplied with the servo is long enough.

![Loose cable loop](media/cable.png)

## Both roll joints

This joint can be combined with the [upper arm roll joint](../Upper_Arm_Roll_SO101/README.md): 7 DoF plus gripper, 8 motors. The gripper can then hold its
pose while the elbow moves out of the way. The parts fit together as they are; the arm gets about 100 g heavier
and the elbow folds up to 6° less.

![Same gripper pose, three elbow positions](media/both_rolls.png)

## Leader arm

The same two parts fit the leader arm. Use the 7.4 V STS3215 with **1/147 (C046)** gear for the roll
joint there: it carries about as much weight as the wrist flex joint, which has that gear in the stock leader.
The follower uses the same servo as its other joints.

## LeRobot

LeRobot's SO-101 classes have six fixed motors. This small add-on adds one or both roll joints without
changing LeRobot itself. **ID setup, calibration and teleoperation checked with LeRobot 0.7.1 and 0.7.2 (main) on
simulated servos, not on a real arm.**

1. Put the two files in one folder, delete the `ROLL_JOINTS` line of a joint you did not build, and run
   `pip install -e .` there.
2. Give the new servo its ID (7 for the forearm, 8 for the upper arm), with only that servo connected:
   ```bash
   python -c "from lerobot_robot_so101_roll import *; SO101RollFollower(SO101RollFollowerConfig(port='/dev/ttyACM0')).bus.setup_motor('forearm_roll')"
   ```
3. Calibrate both arms again, with `--robot.type=so101_roll_follower` and `--teleop.type=so101_roll_leader`.
   Start with the roll joint at 0° and move it to exactly ±90°, not to the stops: LeRobot takes the middle
   of the recorded range as zero.
4. Use the same two types for teleoperation and recording.

Each roll joint adds one value to states and actions, so datasets and policies from the 6-motor arm do not fit.

<details>
<summary>Add-on code for LeRobot</summary>

`pyproject.toml`

```toml
[project]
name = "lerobot_robot_so101_roll"
version = "0.1.0"
```

`lerobot_robot_so101_roll.py`

```python
from dataclasses import dataclass

from lerobot.motors import Motor
from lerobot.robots import RobotConfig
from lerobot.robots.so_follower import SOFollower, SOFollowerRobotConfig
from lerobot.teleoperators import TeleoperatorConfig
from lerobot.teleoperators.so_leader import SOLeader, SOLeaderTeleopConfig

# new joint: (servo ID, comes after). Delete the line of a joint you did not build.
ROLL_JOINTS = {
    "upper_arm_roll": (8, "shoulder_lift"),
    "forearm_roll": (7, "elbow_flex"),
}


def add_roll(arm):
    motors = {}
    for name, motor in arm.bus.motors.items():
        motors[name] = motor
        for roll, (servo_id, after) in ROLL_JOINTS.items():
            if name == after:
                motors[roll] = Motor(servo_id, "sts3215", motor.norm_mode)
    arm.bus = type(arm.bus)(port=arm.config.port, motors=motors, calibration=arm.calibration)


@RobotConfig.register_subclass("so101_roll_follower")
@dataclass
class SO101RollFollowerConfig(SOFollowerRobotConfig):
    pass


class SO101RollFollower(SOFollower):
    config_class = SO101RollFollowerConfig
    name = "so101_roll_follower"

    def __init__(self, config):
        super().__init__(config)
        add_roll(self)


@TeleoperatorConfig.register_subclass("so101_roll_leader")
@dataclass
class SO101RollLeaderConfig(SOLeaderTeleopConfig):
    pass


class SO101RollLeader(SOLeader):
    config_class = SO101RollLeaderConfig
    name = "so101_roll_leader"

    def __init__(self, config):
        super().__init__(config)
        add_roll(self)
```

</details>

## Estimated strength

Simulated peak stress in MPa for solid PLA; infill, layer adhesion and fatigue are not included.

| Load | Stock forearm | Elbow side | Wrist side |
| --- | --- | --- | --- |
| 10 N down at the fingertip | 6 | 7 | 6 |
| 10 N sideways at the fingertip | 7 | 9 | 9 |
| 3 Nm about the roll axis | 18 | 12 | 11 |

## Rebuild

```bash
uv run --with build123d==0.15.0 --with trimesh --with fast-simplification python forearm_roll.py
uv run --with trimesh --with numpy python build_mjcf.py
```

`so101_forearm_roll.xml` is the MuJoCo model; it uses the meshes in `assets/`.
