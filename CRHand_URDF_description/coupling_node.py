"""Convert CR Hand actuator strokes into URDF joint positions.

Subscribes to ``actuator_states`` (sensor_msgs/JointState) with any of these
names, each an actuator stroke in m (0.0 - 0.020):

  index, middle, ring, little, thumb_cm, thumb_mcp

and, depending on the ``mode`` parameter:

  joint_states  publishes every non-fixed joint on ``joint_states``
                (RViz, real hand)
  trajectory    sends every actuator-driven joint (10 hand joints + 16
                dependent linkage joints) to
                ``/joint_trajectory_controller/joint_trajectory`` (Gazebo)

All joint positions come from the linkage tables measured on the Fusion
model (see linkage.py), so the closed actuator linkages stay closed.
"""

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from CRHand_URDF_description.linkage import (
    ACTUATORS, DRIVEN_JOINTS, PASSIVE_REST, hand_joint_positions)

DRIVEN = list(DRIVEN_JOINTS)


class CouplingNode(Node):

    def __init__(self):
        super().__init__('cr_hand_coupling')
        self.mode = self.declare_parameter('mode', 'joint_states').value
        self.move_time = float(self.declare_parameter('move_time', 0.1).value)
        rate = float(self.declare_parameter('publish_rate', 30.0).value)
        if self.mode not in ('joint_states', 'trajectory'):
            raise ValueError(f"mode must be 'joint_states' or 'trajectory', not {self.mode!r}")
        self.strokes = {a: 0.0 for a in ACTUATORS}
        self.dirty = True
        self.create_subscription(JointState, 'actuator_states', self.on_actuators, 10)
        if self.mode == 'joint_states':
            self.pub = self.create_publisher(JointState, 'joint_states', 10)
        else:
            self.pub = self.create_publisher(
                JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(f'CR Hand coupling running in {self.mode} mode')

    def on_actuators(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name in self.strokes:
                self.strokes[name] = pos
        self.dirty = True

    def tick(self):
        q = hand_joint_positions(self.strokes)
        if self.mode == 'joint_states':
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = DRIVEN + list(PASSIVE_REST)
            msg.position = [q[n] for n in msg.name]
            self.pub.publish(msg)
        elif self.dirty:
            self.dirty = False
            traj = JointTrajectory()
            traj.joint_names = DRIVEN
            pt = JointTrajectoryPoint()
            pt.positions = [q[n] for n in DRIVEN]
            sec = int(self.move_time)
            pt.time_from_start = Duration(sec=sec, nanosec=int((self.move_time - sec) * 1e9))
            traj.points = [pt]
            self.pub.publish(traj)


def main(args=None):
    rclpy.init(args=args)
    node = CouplingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
