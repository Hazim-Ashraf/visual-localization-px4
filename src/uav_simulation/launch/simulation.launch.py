from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    models = get_package_share_directory('px4_gazebo_models')
    workspace = os.path.abspath(os.path.join(models, '..', '..', '..', '..', '..'))
    px4_models = os.path.join(workspace, 'PX4-Autopilot', 'Tools', 'simulation', 'gz', 'models')
    # World file selected by the 'world' launch argument (just the filename, e.g.
    # 'simple_city.sdf', 'dynamic_city.sdf', 'desert.sdf' -- see worlds/ for the
    # full set). Only the share-dir prefix can contain spaces, so it alone needs
    # escaping; the filename itself is always plain ASCII, no spaces.
    worlds_dir = os.path.join(models, 'worlds') + os.sep
    gz_launch = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
    # '-s' (server-only) skips the GUI's own scene rendering entirely -- on this
    # machine that GUI process alone was measured burning ~70% of a core for a
    # window nobody's watching during an unattended autonomous_offboard run, which
    # directly eats into the CPU budget the physics/sensor/SLAM pipeline needs to
    # keep simulated time close to real time (see autonomous_offboard.py's
    # px4_time() docstring for why that ratio matters for trajectory pacing).
    gz_flag = PythonExpression(["'-r -s ' if '", LaunchConfiguration('headless'), "' == 'true' else '-r '"])
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('world', default_value='simple_city.sdf'),
        # VS Code launched from Snap exports GTK/SNAP paths.  Those make Gazebo
        # load Snap's incompatible libpthread instead of the system library.
        SetEnvironmentVariable('SNAP', ''),
        SetEnvironmentVariable('SNAP_LIBRARY_PATH', ''),
        SetEnvironmentVariable('GTK_EXE_PREFIX', ''),
        SetEnvironmentVariable('GTK_IM_MODULE_FILE', ''),
        SetEnvironmentVariable('GTK_MODULES', ''),
        SetEnvironmentVariable('GTK_PATH', ''),
        SetEnvironmentVariable('XDG_DATA_HOME', ''),
        SetEnvironmentVariable('XDG_DATA_DIRS', ''),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(models, 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', px4_models),
        # ros_gz_sim parses gz_args with shell-like splitting; escape workspace spaces.
        IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_launch),
                                  launch_arguments={'gz_args': [gz_flag, worlds_dir.replace(' ', '\\ '), LaunchConfiguration('world')]}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', parameters=[{'config_file': os.path.join(get_package_share_directory('uav_simulation'), 'config', 'bridge.yaml')}], output='screen'),
        Node(package='uav_simulation', executable='ground_truth_adapter', output='screen'),
    ])
