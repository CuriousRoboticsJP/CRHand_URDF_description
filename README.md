# CRHand_URDF_description

URDF model, RViz view and Gazebo simulation for the Curious Robotics CR Hand
(5-fingered robotic hand).

The model currently has the 10 servo-driven joints. The spring-loaded passive
joints of the middle, ring and little fingers (13 joints in total on the real
hand) are not modeled yet.

## Requirements

- ROS 2 Jazzy (Ubuntu 24.04)
- Gazebo Harmonic with `ros_gz` and `gz_ros2_control` (for the simulation only)

## Quick start

```bash
mkdir -p ~/cr_hand_ws/src && cd ~/cr_hand_ws/src
git clone https://github.com/CuriousRoboticsJP/CRHand_URDF_description.git
cd ~/cr_hand_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Show the hand in RViz with joint sliders:

```bash
ros2 launch CRHand_URDF_description display.launch.py
```

Run it in Gazebo with a joint trajectory controller:

```bash
ros2 launch CRHand_URDF_description gazebo.launch.py
```

To drive the real hand, see
[cr_pololu_maestro_servo_node](https://github.com/CuriousRoboticsJP/cr_pololu_maestro_servo_node).

## Joints

The 10 joints are named `Revolute 19` to `Revolute 28` (names come from the
Fusion export). Each finger has a base joint on the palm and a second joint.

## License

- The 3D models in `meshes/` are licensed under CC BY-NC 4.0, with an
  additional permission for CR Hand owners to use them commercially with
  their own hands. See [meshes/LICENSE.md](meshes/LICENSE.md).
- Everything else is licensed under the Apache License 2.0. See [LICENSE](LICENSE).

Contact: admin@curious-robotics.com
