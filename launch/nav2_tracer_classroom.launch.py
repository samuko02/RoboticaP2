import os
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory


def launch_setup(context, *args, **kwargs):
    package_name = 'diff_robot_urdf'

    pkg_share = get_package_share_directory(package_name)
    ros_gz_sim_pkg = get_package_share_directory('ros_gz_sim')
    nav2_bringup_pkg = get_package_share_directory('nav2_bringup')

    world = LaunchConfiguration('world').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time')

    xacro_file = os.path.join(pkg_share, 'urdf', 'tracer_v1.xacro')
    bridge_config = os.path.join(pkg_share, 'config', 'ros_gz_bridge.yaml')

    map_file = os.path.join(pkg_share, 'maps', 'tracer_classroom_from_sdf.yaml')
    nav2_params = os.path.join(pkg_share, 'config', 'nav2_tracer_params.yaml')
    rviz_config = os.path.join(pkg_share, 'config', 'nav2_tracer_classroom.rviz')

    urdf_tmp = os.path.join(tempfile.gettempdir(), 'tracer_v1.urdf')
    os.system(f"xacro {xacro_file} -o {urdf_tmp}")

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_pkg, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': f'-r {world}'
        }.items()
    )

    robot_description = Command(['xacro ', xacro_file])

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description
        }]
    )

    joint_state_pub = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'source_list': ['/joint_states']
        }]
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-name', 'tracer',
            '-file', urdf_tmp,
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.3'
        ]
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{
            'config_file': bridge_config
        }]
    )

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
            'namespace': ''
        }.items()
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{
            'use_sim_time': True
        }]
    )

    return [
        gz_sim,
        rsp,
        joint_state_pub,
        spawn_robot,
        bridge,

        # Espera a que Gazebo, /clock, /tf, /odom y /scan estén disponibles
        TimerAction(period=6.0, actions=[nav2]),

        # Abre RViz después de que Nav2 haya sido gestionado por lifecycle_manager
        TimerAction(period=12.0, actions=[rviz])
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('diff_robot_urdf')
    world_file = os.path.join(pkg_share, 'worlds', 'tracer_classroom.sdf')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true'
        ),
        DeclareLaunchArgument(
            'world',
            default_value=world_file
        ),
        OpaqueFunction(function=launch_setup)
    ])