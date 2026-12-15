from launch_ros.actions import Node
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition
import xacro
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    share_dir = get_package_share_directory('CRHand_URDF_description')

    xacro_file = os.path.join(share_dir, 'urdf', 'CRHand_URDF.xacro')
    robot_urdf = xacro.process_file(xacro_file).toxml()
    with open(os.path.join(share_dir, 'urdf', 'actuators.urdf')) as f:
        actuators_urdf = f.read()

    rviz_config_file = os.path.join(share_dir, 'config', 'display.rviz')

    gui = LaunchConfiguration('gui')
    coupled = LaunchConfiguration('coupled')
    gui_arg = DeclareLaunchArgument(
        name='gui', default_value='True',
        description='Show slider GUI')
    coupled_arg = DeclareLaunchArgument(
        name='coupled', default_value='True',
        description='True: one stroke slider per finger actuator, MP and PIP move together '
                    'as on the real hand. False: one slider per URDF joint.')

    def when(coupled_on, gui_on):
        """Condition: coupled == coupled_on and gui == gui_on."""
        return IfCondition(PythonExpression([
            "('", coupled, "'.lower() == 'true') == ", str(coupled_on), " and ",
            "('", gui, "'.lower() == 'true') == ", str(gui_on)]))

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_urdf}]
    )

    # Coupled mode: actuator sliders -> actuator_states -> cr_hand_coupling -> joint_states
    actuator_gui_node = Node(
        condition=when(True, True),
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='actuator_sliders',
        parameters=[{'robot_description': actuators_urdf}],
        remappings=[('joint_states', 'actuator_states'),
                    ('robot_description', 'actuator_description')]
    )
    actuator_nogui_node = Node(
        condition=when(True, False),
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='actuator_defaults',
        parameters=[{'robot_description': actuators_urdf}],
        remappings=[('joint_states', 'actuator_states'),
                    ('robot_description', 'actuator_description')]
    )

    coupling_node = Node(
        condition=IfCondition(coupled),
        package='CRHand_URDF_description',
        executable='cr_hand_coupling',
        name='cr_hand_coupling',
        parameters=[{'mode': 'joint_states'}]
    )

    # Uncoupled mode: one slider per URDF joint (as before)
    joint_state_publisher_node = Node(
        condition=when(False, False),
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher'
    )
    joint_state_publisher_gui_node = Node(
        condition=when(False, True),
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui'
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen'
    )

    return LaunchDescription([
        gui_arg,
        coupled_arg,
        robot_state_publisher_node,
        actuator_gui_node,
        actuator_nogui_node,
        coupling_node,
        joint_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_node
    ])
