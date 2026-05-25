"""
Launch completo para Práctica 2 - Navegación Autónoma con NAV2 + EKF

Secuencia de lanzamiento:
  1. Gazebo (simulación + /clock)
  2. robot_state_publisher + joint_state_publisher + spawn robot
  3. ros_gz_bridge  (clock, cmd_vel, odom, scan, imu)
  4. EKF (robot_localization)  →  publica odom→base_link TF
  5. NAV2 bringup (AMCL, planificador, controlador…)
  6. RViz2

TF chain resultante:
  map ←[AMCL]← odom ←[EKF]← base_link ←[RSP estático]← lidar_link / imu_link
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

    pkg_share       = get_package_share_directory(package_name)
    ros_gz_sim_pkg  = get_package_share_directory('ros_gz_sim')
    nav2_bringup_pkg = get_package_share_directory('nav2_bringup')

    world        = LaunchConfiguration('world').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time')
    headless     = LaunchConfiguration('headless').perform(context)

    gz_args = f'-s -r {world}' if headless == 'true' else f'-r {world}'

    xacro_file   = os.path.join(pkg_share, 'urdf',   'tracer_v1.xacro')
    bridge_cfg   = os.path.join(pkg_share, 'config', 'ros_gz_bridge_ekf.yaml')
    ekf_cfg      = os.path.join(pkg_share, 'config', 'ekf.yaml')
    map_file     = os.path.join(pkg_share, 'maps',   'tracer_classroom_from_sdf.yaml')
    nav2_params  = os.path.join(pkg_share, 'config', 'nav2_tracer_params.yaml')
    rviz_cfg     = os.path.join(pkg_share, 'config', 'nav2_tracer_classroom.rviz')

    # Pre-generar el URDF para poder pasárselo a Gazebo como fichero
    urdf_tmp = os.path.join(tempfile.gettempdir(), 'tracer_v1_ekf.urdf')
    os.system(f'xacro {xacro_file} -o {urdf_tmp}')

    # ─── 1. Simulador Gazebo ────────────────────────────────────────────────
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_pkg, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    # ─── 2. Robot state publisher ───────────────────────────────────────────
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

    # ─── 3. Spawn robot en Gazebo ───────────────────────────────────────────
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

    # ─── 4. Bridge ROS ↔ Gazebo (sin bridge de TF; el EKF publica el TF) ──
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{'config_file': bridge_cfg}],
    )

    # ─── 5. EKF - fusión IMU + odometría de ruedas ─────────────────────────
    # Espera a que Gazebo publique /clock, /odom y /imu antes de arrancar
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_cfg, {'use_sim_time': True}],
    )

    # ─── 6. NAV2 bringup ────────────────────────────────────────────────────
    # Espera a que el EKF publique la TF odom→base_link antes de arrancar
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_pkg, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'True',
            'map': map_file,
            'params_file': nav2_params,
            'autostart': 'True',
            'slam': 'False',
            'use_namespace': 'False',
            'namespace': '',
        }.items(),
    )

    # ─── 7. RViz2 ───────────────────────────────────────────────────────────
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
        # EKF arranca tras 5 s para dar tiempo a que Gazebo publique sensores
        TimerAction(period=5.0, actions=[ekf]),
        # NAV2 arranca tras 10 s (EKF necesita ~3-4 s para converger)
        TimerAction(period=10.0, actions=[nav2]),
        # RViz abre cuando NAV2 ya está activo
        TimerAction(period=18.0, actions=[rviz]),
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
