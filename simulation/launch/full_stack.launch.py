"""Full autonomous trackdrive stack: simulation, perception, SLAM, planning and control."""
import os
import shutil
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from fsai_common.missions import TRACKDRIVE_LAYOUTS


def start(context):
    track = LaunchConfiguration('track').perform(context)
    if track not in TRACKDRIVE_LAYOUTS:
        raise ValueError(f'Unsupported trackdrive layout: {track}')
    # Two servers publish identically named sensors at different simulation times.
    existing = subprocess.run(['pgrep', '-f', '^gz sim( |$)'], capture_output=True, text=True)
    if existing.returncode == 0:
        raise RuntimeError('Gazebo server already running (PIDs ' + existing.stdout.strip()
                           + '). Stop the previous simulation before launching this stack.')
    if not shutil.which('nvcc'):
        raise RuntimeError('nvcc is missing from PATH; export PATH=/usr/local/cuda/bin:$PATH')
    sim = get_package_share_directory('simulation')
    perception = get_package_share_directory('ultralytics_ros')
    control = get_package_share_directory('control')
    common = {'use_sim_time': True}
    def node(package, executable, extra=None):
        return Node(package=package, executable=executable, output='screen',
                    parameters=[common, extra or {}])
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            sim, 'launch', 'dynamic_event.launch.py')), launch_arguments={
                'event': track, 'drive': 'torque', 'publish_initial_map_tf': 'false',
                'odom': LaunchConfiguration('odom'), 'gui': LaunchConfiguration('gui')}.items()),
        IncludeLaunchDescription(AnyLaunchDescriptionSource(os.path.join(
            perception, 'launch', 'predict_with_cloud.launch.xml')), launch_arguments={
                'sim': 'true', 'use_sim_time': 'true', 'device': 'cuda:0',
                'verbose': 'false', 'yolo_model': 'conev11n.pt'}.items()),
        node('mission_supervisor', 'lap_counter'),
        node('slam', 'fastslam_node.py'),
        node('path_planning', 'pathfinder_slam.py', {'event': 'trackdrive'}),
        node('control', 'lidar_cone_obstacles.py'),
        node('mission_supervisor', 'mission_control', {'event': 'trackdrive', 'laps_trackdrive': 10}),
        Node(package='control', executable='mppi_controller.py', output='screen', parameters=[
            os.path.join(control, 'config', 'mppi_controller.yaml'),
            os.path.join(control, 'config', 'trackdrive_overrides.yaml')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('track', default_value='trackdrive_1', choices=list(TRACKDRIVE_LAYOUTS)),
        DeclareLaunchArgument('odom', default_value='wheel', choices=['wheel', 'ground_truth']),
        DeclareLaunchArgument('gui', default_value='false'),
        OpaqueFunction(function=start),
    ])
