import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_dir = get_package_share_directory('mobile_manipulator_bot')
    pkg_ros_gz = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(pkg_dir, 'urdf', 'mobile_ur5e.urdf.xacro')
    world_file = os.path.join(pkg_dir, 'worlds', 'warehouse_pick.sdf')
    bridge_config = os.path.join(pkg_dir, 'config', 'bridge.yaml')
    ctrl_config = os.path.join(pkg_dir, 'config', 'ros2_controllers.yaml')

    robot_desc = xacro.process_file(xacro_file).toxml()
    urdf_out = '/tmp/mobile_ur5e.urdf'
    with open(urdf_out, 'w') as f:
        f.write(robot_desc)

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
        output='screen',
    )

    spawn_robot = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                arguments=['-name', 'mobile_ur5e', '-file', urdf_out, '-x', '0.0', '-y', '0.0', '-z', '0.05'],
                output='screen',
            )
        ],
    )

    spawn_controllers = TimerAction(
        period=7.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager', '--param-file', ctrl_config],
                output='screen',
            ),
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['arm_controller', '--controller-manager', '/controller_manager', '--param-file', ctrl_config],
                output='screen',
            ),
        ],
    )

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config}],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        gz_sim,
        rsp,
        spawn_robot,
        spawn_controllers,
        gz_bridge,
        rviz,
    ])
