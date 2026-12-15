"""Wait for one /joint_states message that names every movable joint of the URDF.

Usage: python3 wait_for_joint_states.py <expanded URDF file> <timeout in s>
Exits 0 when such a message arrives, 1 otherwise.
"""
import sys
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


def main():
    urdf_file, timeout = sys.argv[1], float(sys.argv[2])
    robot = ET.parse(urdf_file).getroot()
    expected = {j.get('name') for j in robot.findall('joint') if j.get('type') != 'fixed'}

    rclpy.init()
    node = rclpy.create_node('ci_wait_for_joint_states')
    seen = {}

    def on_msg(msg):
        seen['names'] = set(msg.name)

    node.create_subscription(JointState, '/joint_states', on_msg, qos_profile_sensor_data)
    deadline = time.monotonic() + timeout
    ok = False
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.5)
        if 'names' in seen and expected <= seen['names']:
            ok = True
            break
    node.destroy_node()
    rclpy.shutdown()

    if ok:
        print(f'/joint_states has all {len(expected)} movable joints')
        return 0
    if 'names' not in seen:
        print(f'No /joint_states message within {timeout:.0f} s')
    else:
        print('/joint_states is missing joints:', sorted(expected - seen['names']))
    return 1


if __name__ == '__main__':
    sys.exit(main())
