"""
Launch autónomo para mapeo SLAM con Gazebo - Práctica 2

Incluye todo lo necesario en un único lanzador:
  - Gazebo (mundo tracer_classroom)
  - robot_state_publisher + joint_state_publisher
  - Spawn del robot
  - Bridge ROS ↔ Gazebo (con TF del DiffDrive)
  - SLAM Toolbox (online async)
  - Teleop PS4 (joy + teleop_twist_joy)
  - RViz2 para visualizar el mapa en construcción

Flujo operativo:
  1. Lanzar este fichero
  2. Mover el robot con el mando PS4 (mantener L1 + joystick izquierdo)
  3. Guardar el mapa cuando sea suficiente:
     ros2 run nav2_map_server map_saver_cli -f ~/mapa_sala
"""

import os
import tempfile

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory


def launch_setup(context, *args, **kwargs):
    package_name = 'diff_robot_urdf'

    pkg_share        = get_package_share_directory(package_name)
    ros_gz_sim_pkg   = get_package_share_directory('ros_gz_sim')
    slam_toolbox_pkg = get_package_share_directory('slam_toolbox')

    world        = LaunchConfiguration('world').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time')
    headless     = LaunchConfiguration('headless').perform(context)

    # Modo headless: Gazebo corre sin ventana 3D (más rápido en WSL2)
    gz_args = f'-s -r {world}' if headless == 'true' else f'-r {world}'

    xacro_file       = os.path.join(pkg_share, 'urdf',   'tracer_v1.xacro')
    bridge_cfg       = os.path.join(pkg_share, 'config', 'ros_gz_bridge.yaml')
    slam_params_file = os.path.join(pkg_share, 'config', 'mapper_params_online_async.yaml')
    ps4_config_file  = os.path.join(pkg_share, 'config', 'ps4_teleop.yaml')
    rviz_cfg         = os.path.join(pkg_share, 'config', 'mapping.rviz')

    urdf_tmp = os.path.join(tempfile.gettempdir(), 'tracer_v1_slam.urdf')
    os.system(f'xacro {xacro_file} -o {urdf_tmp}')

    # ─── Gazebo ─────────────────────────────────────────────────────────────
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_pkg, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    # ─── Robot State Publisher ───────────────────────────────────────────────
    robot_description = Command(['xacro ', xacro_file])

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description,
        }],
    )

    joint_state_pub = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'source_list': ['/joint_states'],
        }],
    )

    # ─── Spawn robot ─────────────────────────────────────────────────────────
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-name', 'tracer',
            '-file', urdf_tmp,
            '-x', '0.0', '-y', '0.0', '-z', '0.3',
        ],
    )

    # ─── Bridge ROS ↔ Gazebo ─────────────────────────────────────────────────
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{'config_file': bridge_cfg}],
    )

    # ─── SLAM Toolbox (online async) ─────────────────────────────────────────
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_pkg, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'slam_params_file': slam_params_file,
        }.items(),
    )

    # ─── Teleop con mando PS4 ────────────────────────────────────────────────
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        parameters=[ps4_config_file],
        output='screen',
    )

    teleop_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy',
        parameters=[ps4_config_file],
        remappings=[('/cmd_vel', '/cmd_vel')],
        output='screen',
    )

    # ─── RViz2 para visualizar el mapa en construcción ───────────────────────
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_cfg],
        parameters=[{'use_sim_time': True}],
    )

    return [
        gz_sim,
        rsp,
        joint_state_pub,
        spawn_robot,
        bridge,
        joy_node,
        teleop_node,
        # SLAM y RViz arrancan cuando Gazebo ya publica /scan
        TimerAction(period=5.0, actions=[slam]),
        TimerAction(period=8.0, actions=[rviz]),
    ]


def generate_launch_description():
    pkg_share  = get_package_share_directory('diff_robot_urdf')
    world_file = os.path.join(pkg_share, 'worlds', 'tracer_classroom.sdf')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('world', default_value=world_file),
        DeclareLaunchArgument(
            'headless',
            default_value='true',
            description='true = Gazebo sin GUI (recomendado WSL2), false = con ventana 3D'
        ),
        OpaqueFunction(function=launch_setup),
    ])
