import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    package_name = 'CRHand_URDF_description'
    robot_name = 'CRHand_URDF'
    share_dir = get_package_share_directory(package_name)
    xacro_file = os.path.join(share_dir, 'urdf', f'{robot_name}.xacro')

    # Weld the hand to the world so it does not fall in the simulation.
    robot_description_config = xacro.process_file(
        xacro_file, mappings={'fix_to_world': 'true'})
    robot_urdf = robot_description_config.toxml()

    # Let Gazebo resolve package://CRHand_URDF_description/meshes/... URIs.
    gz_resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.dirname(share_dir))

    # robot_state_publisher node
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[
            {'robot_description': robot_urdf},
            {'use_sim_time': True}
        ]
    )

    # Launch Gazebo Sim (gz sim) with an empty world
    gazebo_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            ])
        ]),
        launch_arguments={'gz_args': '-r -v 4 empty.sdf'}.items()
    )

    # Spawn entity in Gazebo Sim
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', robot_name,
            '-string', robot_urdf,
            '-allow_renaming', 'true'
        ],
        output='screen'
    )

    robot_controllers = PathJoinSubstitution(
        [
            FindPackageShare(package_name),
            'config',
            'ros2_controller.yaml',
        ]
    )

    # Joint states come from joint_state_broadcaster (no joint_state_publisher,
    # which would publish conflicting zero positions on /joint_states).
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--param-file',
            robot_controllers,
        ],
    )

    joint_trajectory_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_trajectory_controller',
            '--param-file',
            robot_controllers,
        ],
    )

    gz_ros2_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen'
    )

    # Start the controllers only after the hand has been spawned
    # (the controller manager lives inside the gz_ros2_control plugin).
    start_broadcaster_after_spawn = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    start_controller_after_broadcaster = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[joint_trajectory_controller_spawner],
        )
    )

    # Stroke sliders (one per actuator) -> cr_hand_coupling -> joint_trajectory_controller.
    # MP and PIP of each finger move together as on the real hand.
    with open(os.path.join(share_dir, 'urdf', 'actuators.urdf')) as f:
        actuators_urdf = f.read()
    actuator_sliders = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='actuator_sliders',
        parameters=[{'robot_description': actuators_urdf}],
        remappings=[('joint_states', 'actuator_states'),
                    ('robot_description', 'actuator_description')],
    )
    coupling = Node(
        package='CRHand_URDF_description',
        executable='cr_hand_coupling',
        name='cr_hand_coupling',
        parameters=[{'mode': 'trajectory', 'use_sim_time': True}],
        output='screen',
    )
    start_sliders_after_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_trajectory_controller_spawner,
            on_exit=[actuator_sliders, coupling],
        )
    )

    return LaunchDescription([
        gz_resource_path,
        robot_state_publisher_node,
        gazebo_sim,
        spawn_entity,
        gz_ros2_bridge,
        start_broadcaster_after_spawn,
        start_controller_after_broadcaster,
        start_sliders_after_controller
    ])
