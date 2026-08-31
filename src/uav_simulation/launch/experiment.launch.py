"""Launch Gazebo, bridges, ground truth, and CSV recording for one experiment."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
def generate_launch_description():
    simulation=os.path.join(get_package_share_directory('uav_simulation'),'launch','simulation.launch.py')
    return LaunchDescription([DeclareLaunchArgument('csv_path',default_value=''),DeclareLaunchArgument('headless',default_value='false'),DeclareLaunchArgument('world',default_value='simple_city.sdf'),IncludeLaunchDescription(PythonLaunchDescriptionSource(simulation),launch_arguments={'headless':LaunchConfiguration('headless'),'world':LaunchConfiguration('world')}.items()),Node(package='visual_localization',executable='trajectory_recorder',parameters=[{'csv_path':LaunchConfiguration('csv_path')}],output='screen')])
