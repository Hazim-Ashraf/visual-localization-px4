"""Start the stereo ORB-SLAM3 node against the x500_stereo calibration."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory('orb_slam3_ros2')
    settings_default = os.path.join(share_dir, 'config', 'x500_stereo.yaml')
    # libORB_SLAM3.so (src/ORB_SLAM3_prebuilt/lib) was built with an absolute
    # DT_RUNPATH to its private libDBoW2.so/libg2o.so from wherever it was
    # originally compiled. LD_LIBRARY_PATH takes priority over that DT_RUNPATH,
    # which is what makes this workspace's own vendored copies actually get
    # used instead. See orb_slam3_ros2/CMakeLists.txt for the full explanation.
    workspace = os.path.abspath(os.path.join(share_dir, '..', '..', '..', '..'))
    orb_slam3_lib_dir = os.path.join(workspace, 'src', 'ORB_SLAM3_prebuilt', 'lib')
    return LaunchDescription([
        DeclareLaunchArgument('settings_path', default_value=settings_default),
        DeclareLaunchArgument('use_viewer', default_value='true'),
        AppendEnvironmentVariable('LD_LIBRARY_PATH', orb_slam3_lib_dir),
        Node(
            package='orb_slam3_ros2',
            executable='stereo_node',
            output='screen',
            # The vendored ORB-SLAM3 binary can abort (SIGABRT) on a NaN reaching
            # Sophus::SO3::exp() during its own reinitialization after a tracking
            # loss -- a robustness bug inside the prebuilt library itself (no
            # source available here to patch; see "Accuracy notes" in the
            # project README). respawn keeps a long recording alive through that
            # instead of losing everything after it: trajectory_recorder is a
            # separate node and keeps running across the restart, so recording
            # just resumes (after a fresh vocabulary load) once the respawned
            # node re-initializes and starts publishing again.
            respawn=True,
            respawn_delay=2.0,
            parameters=[{
                'settings_path': LaunchConfiguration('settings_path'),
                'use_viewer': LaunchConfiguration('use_viewer'),
            }],
        ),
    ])
