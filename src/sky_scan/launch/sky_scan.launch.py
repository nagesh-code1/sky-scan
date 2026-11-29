"""SKY-SCAN: one command -> Gazebo world + drone + bridge + RViz2 + autonomous mission.

    ros2 launch sky_scan sky_scan.launch.py            # Gazebo GUI + RViz2 + mission
    ros2 launch sky_scan sky_scan.launch.py headless:=true rviz:=false   # CI / test
    ros2 launch sky_scan sky_scan.launch.py mission:=false              # fly nothing, just spawn
    ros2 launch sky_scan sky_scan.launch.py headless:=true rviz:=false record:=true
        # saves overview + POV frames to ~/sky_scan_rec for the demo video (record.sh)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SPAWN_Z = 0.12          # skids rest on the floor at this base height
# Private channels so SKY-SCAN never mixes topics (/clock, /scan, ...) with another
# Gazebo/ROS project running on the same machine.
GZ_PARTITION = 'sky_scan'
ROS_DOMAIN_ID = '88'
MISSION_DELAY_S = 4.0   # give Gazebo time to load the drone before the mission starts
REC_DIR = os.path.expanduser('~/sky_scan_rec')


def generate_launch_description():
    pkg = get_package_share_directory('sky_scan')
    world = os.path.join(pkg, 'worlds', 'indoor.sdf')
    gui_cfg = os.path.join(pkg, 'config', 'gui.config')
    xacro_file = os.path.join(pkg, 'urdf', 'sky_scan.urdf.xacro')
    bridge_cfg = os.path.join(pkg, 'config', 'bridge.yaml')
    mission_cfg = os.path.join(pkg, 'config', 'mission.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'sky_scan.rviz')

    headless = LaunchConfiguration('headless')
    rviz = LaunchConfiguration('rviz')
    mission = LaunchConfiguration('mission')
    record = LaunchConfiguration('record')
    with open(os.path.join(pkg, 'worlds', 'overview_camera.sdf.in')) as f:
        overview_sdf = f.read().replace('@REC_DIR@', REC_DIR)
    cameras_needed = PythonExpression(["'", rviz, "' == 'true' or '", record, "' == 'true'"])

    gz_args = PythonExpression([
        "'-r -s --headless-rendering " + world + "' if '", headless,
        "' == 'true' else '-r " + world + " --gui-config " + gui_cfg + "'"])

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' record:=', record, ' record_dir:=', REC_DIR]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo server only (no GUI window)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument('mission', default_value='true',
                              description='Start the autonomous mission node'),
        DeclareLaunchArgument('record', default_value='false',
                              description='Save overview + POV camera frames to ~/sky_scan_rec'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg, 'worlds')),
        SetEnvironmentVariable('GZ_PARTITION', GZ_PARTITION),
        SetEnvironmentVariable('ROS_DOMAIN_ID', ROS_DOMAIN_ID),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items()),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
             output='screen'),

        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'indoor', '-name', 'sky_scan', '-topic', 'robot_description',
                        '-x', '0', '-y', '0', '-z', str(SPAWN_Z)]),

        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}]),

        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
             parameters=[{'use_sim_time': True}], condition=IfCondition(rviz)),

        # Camera images -> ROS only when RViz shows them or we record (Gazebo renders a
        # camera only while someone subscribes, so headless tests skip that cost).
        Node(package='ros_gz_image', executable='image_bridge',
             arguments=['/sky_scan/camera', '/sky_scan/overview'],
             parameters=[{'use_sim_time': True}], output='screen',
             condition=IfCondition(cameras_needed)),

        Node(package='ros_gz_sim', executable='create', output='screen',
             # create overrides the model's <pose>, so the camera pose is given here
             arguments=['-world', 'indoor', '-name', 'overview_camera', '-string', overview_sdf,
                        '-x', '7', '-y', '-8.5', '-z', '16',
                        '-R', '0', '-P', '1.08', '-Y', '1.5708'],
             condition=IfCondition(record)),

        TimerAction(period=MISSION_DELAY_S, actions=[
            Node(package='sky_scan', executable='mission', name='sky_scan_mission',
                 parameters=[mission_cfg], output='screen', condition=IfCondition(mission)),
        ]),
    ])
