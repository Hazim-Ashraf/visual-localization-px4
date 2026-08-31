"""One-command Gazebo + PX4 SITL + Micro XRCE-DDS + stereo SLAM + trajectory recording.

Everything except keyboard teleop (which needs its own interactive terminal
and can't run inside a launch file) starts from this single file, so a normal
session is just two terminals: this one, and `ros2 run uav_control
keyboard_offboard` in the other.
"""
import os
import shutil
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction, Shutdown, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def start_stack(context):
    workspace = os.path.abspath(os.path.join(get_package_share_directory('uav_simulation'), '..', '..', '..', '..', '..'))
    px4_default = os.path.join(workspace, 'PX4-Autopilot', 'build', 'px4_sitl_default', 'bin', 'px4')
    px4 = LaunchConfiguration('px4_executable').perform(context) or px4_default
    agent = LaunchConfiguration('dds_agent').perform(context)
    agent_path = shutil.which(agent)
    missing = []
    if not agent_path: missing.append('Micro XRCE-DDS Agent not found: ' + agent)
    if not os.path.isfile(px4) or not os.access(px4, os.X_OK): missing.append('PX4 SITL executable not found: ' + px4)
    if missing:
        return [LogInfo(msg='ERROR: ' + '; '.join(missing) + '. Build PX4 SITL and install MicroXRCEAgent, then run this launch again.'), Shutdown()]
    experiment = os.path.join(get_package_share_directory('uav_simulation'), 'launch', 'experiment.launch.py')
    stereo_slam = os.path.join(get_package_share_directory('orb_slam3_ros2'), 'launch', 'stereo.launch.py')
    px4_build = os.path.dirname(os.path.dirname(px4))
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(experiment),
                                  launch_arguments={'headless': LaunchConfiguration('headless'), 'world': LaunchConfiguration('world')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(stereo_slam),
                                  launch_arguments={'use_viewer': LaunchConfiguration('use_viewer')}.items()),
        ExecuteProcess(cmd=[agent_path, 'udp4', '-p', '8888'], name='micro_xrce_agent', output='screen'),
        TimerAction(period=5.0, actions=[ExecuteProcess(
            cmd=[px4], cwd=px4_build, name='px4_sitl', output='screen',
            additional_env={'PX4_SIM_MODEL': 'gz_x500', 'PX4_GZ_STANDALONE': '1', 'PX4_GZ_MODEL_NAME': 'x500_stereo'})]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('dds_agent', default_value='MicroXRCEAgent'),
        DeclareLaunchArgument('px4_executable', default_value=''),
        DeclareLaunchArgument('use_viewer', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('world', default_value='simple_city.sdf'),
        OpaqueFunction(function=start_stack),
    ])
