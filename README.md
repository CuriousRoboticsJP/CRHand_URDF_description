# CRHand_URDF_description

[![CI](https://github.com/CuriousRoboticsJP/CRHand_URDF_description/actions/workflows/ci.yml/badge.svg)](https://github.com/CuriousRoboticsJP/CRHand_URDF_description/actions/workflows/ci.yml)

URDF model, RViz view and Gazebo simulation for the Curious Robotics CR Hand
(5-fingered robotic hand).

The model has all 13 joints of the real hand: 10 actuator-driven joints and
3 spring-loaded passive joints at the bases of the middle, ring and little
fingers.

## Requirements

- ROS 2 Jazzy (Ubuntu 24.04)
- Gazebo Harmonic with `ros_gz` and `gz_ros2_control` (for the simulation only)

ROS 2 Humble (Ubuntu 22.04) with Gazebo Fortress also works. CI builds the
package and starts the RViz view and the Gazebo simulation on both Jazzy and
Humble.

## Quick start

```bash
mkdir -p ~/cr_hand_ws/src && cd ~/cr_hand_ws/src
git clone https://github.com/CuriousRoboticsJP/CRHand_URDF_description.git
cd ~/cr_hand_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Show the hand in RViz. There is one slider per actuator (stroke in m,
0 - 0.020), and every joint moves as on the real hand:

```bash
ros2 launch CRHand_URDF_description display.launch.py
```

To move each URDF joint on its own slider instead, add `coupled:=False`
(the actuator linkages are then not kept closed).

Run it in Gazebo. The same stroke sliders drive `joint_trajectory_controller`
through the coupling node:

```bash
ros2 launch CRHand_URDF_description gazebo.launch.py
```

To drive the real hand, see
[cr_pololu_maestro_servo_node](https://github.com/CuriousRoboticsJP/cr_pololu_maestro_servo_node).

## Online URDF checker

[docs/checker](docs/checker/index.html) is a web page that shows this URDF in
3D for customers. It has one slider per actuator and per joint, and shows
joint axes, link frames and centres of mass. It shows Japanese when the browser
language is Japanese and English otherwise; add `?lang=ja` or `?lang=en` to
the URL to choose. It reads `meshes/` directly, plus
`docs/checker/robot.urdf` and `docs/checker/linkage.json`. After changing the
URDF or the linkage tables, regenerate those two files:

```bash
python3 docs/checker/update.py
```

## Actuators and closed linkages

Six linear actuators (PQ12, 0 - 20 mm stroke) drive the hand:

| Actuator | Moves | Stroke 0 mm | Stroke 20 mm |
|---|---|---|---|
| `index`, `middle`, `ring`, `little` | MP and PIP of that finger | MP 0, PIP 0 deg | MP 90, PIP 90 deg |
| `thumb_cm` | thumb CM (`Revolute 28`) | -3.1 deg | 93.1 deg |
| `thumb_mcp` | thumb MCP (`Revolute 27`) | 35.9 deg | 87.2 deg |

The relation is not linear (finger at 10 mm: MP 45.7 deg, PIP 59.6 deg).
Thumb angles use the Fusion joint values (CM: Fusion value + 90 deg).

Each actuator body swings on a pin, so each actuator closes a loop, and each
finger also has a four-bar (coupler) link between MP and PIP. URDF cannot
describe closed loops, so the model has a link for every actuator body,
actuator rod and finger coupler, on these dependent joints:

- `<actuator>_actuator_swing`: actuator body on its base pin
- `<actuator>_actuator_slide`: actuator rod (equals the stroke)
- `<finger>_coupler`: coupler link (`<finger>_coupler_link`) of the finger four-bar

`CRHand_URDF_description/linkage.py` holds tables measured on the Fusion
model (0.5 mm steps) for all of these joints and interpolates them, so for
any stroke every link is where the real mechanism puts it.
`hand_joint_positions({'index': 0.01, ...})` returns all joint positions.

The `cr_hand_coupling` node subscribes to `actuator_states`
(`sensor_msgs/JointState`; names `index`, `middle`, `ring`, `little`,
`thumb_cm`, `thumb_mcp`; stroke in m). With `mode:=joint_states` it publishes
all joints on `joint_states` (RViz, real hand). With `mode:=trajectory` it
sends the 26 actuator-driven joints to
`/joint_trajectory_controller/joint_trajectory` (Gazebo).

```bash
ros2 run CRHand_URDF_description cr_hand_coupling --ros-args -p mode:=joint_states
```

In Gazebo every actuator-driven joint is position-controlled to the value
from the tables, so the loops stay closed. The loops are not solved by the
physics engine, so actuator forces and contact forces are approximate. The
actuator, rod and coupler links have no collision geometry.

## Joints

| Joint | Finger | Role | Type |
|---|---|---|---|
| `Revolute 28` | thumb | CM | actuator-driven |
| `Revolute 27` | thumb | MCP | actuator-driven |
| `Revolute 20` | index | MP | actuator-driven |
| `Revolute 19` | index | PIP | actuator-driven |
| `Revolute 29` | middle | base (spread) | passive, spring-loaded |
| `Revolute 22` | middle | MP | actuator-driven |
| `Revolute 21` | middle | PIP | actuator-driven |
| `Revolute 30` | ring | base (spread) | passive, spring-loaded |
| `Revolute 24` | ring | MP | actuator-driven |
| `Revolute 23` | ring | PIP | actuator-driven |
| `Revolute 31` | little | base (spread) | passive, spring-loaded |
| `Revolute 26` | little | MP | actuator-driven |
| `Revolute 25` | little | PIP | actuator-driven |

The names of the 10 actuator-driven joints are the same as in earlier versions.
The thumb CM and MCP angles follow the Fusion joint values (see above).
The MP and PIP joints of the four fingers have a 0 - 90 deg range (0 = straight).

Each passive joint can adduct from its abducted rest position until the
finger is parallel to the index finger. 0 is parallel to the index finger and
a positive angle spreads the finger away from it:

| Joint | Finger | Range | Rest position (spring) |
|---|---|---|---|
| `Revolute 29` | middle | 0 to 2 deg | 2 deg |
| `Revolute 30` | ring | 0 to 4 deg | 4 deg |
| `Revolute 31` | little | 0 to 6 deg | 6 deg |

The passive joints are not commanded by `joint_trajectory_controller`. In
Gazebo a spring holds them at the rest position, and `joint_state_broadcaster`
publishes their positions. The ranges, damping and spring stiffness are set at
the top of `urdf/CRHand_URDF.xacro` (`middle_abduction`, `ring_abduction`,
`little_abduction`, `passive_damping`, `passive_stiffness`).

With the real hand, publish the 3 passive joints on `/joint_states` too
(for example at the rest positions 2, 4 and 6 deg), otherwise
`robot_state_publisher` cannot place the middle, ring and little fingers.

Link masses use a uniform density of 1541 kg/m^3, as in earlier versions.

## License

- The 3D models in `meshes/` are licensed under CC BY-NC 4.0, with an
  additional permission for CR Hand owners to use them commercially with
  their own hands. See [meshes/LICENSE.md](meshes/LICENSE.md).
- Everything else is licensed under the Apache License 2.0. See [LICENSE](LICENSE).

Contact: admin@curious-robotics.com
