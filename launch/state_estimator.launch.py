"""state_estimator.launch.py

Bundled Phase 3A.3 state estimator: Marvelmind bridge + IMU relay +
robot_localization EKF + pose mixer, in one launch.

Topology
--------
  External inputs (raw upstream topics, unchanged):
    /<robot_ns>/odom              wheel odometry from turtlebot3_node
    /<robot_ns>/imu               raw IMU         from turtlebot3_node
    /<robot_ns>/marvelmind_pose   raw MM pose     from tb3_beacon_bridge.service

  Internal:
    imu_relay republishes /imu -> /imu_relay (covariance fixed)
    marvelmind_bridge republishes /marvelmind_pose -> /marvelmind/pose
        (covariance + topic name fixed, duplicate stamps dropped)
    robot_localization EKF subscribes to odom, imu_relay, marvelmind/pose
        and publishes its fused estimate on /<robot_ns>/odometry/filtered
        (default name, no remap).
    pose_mixer reads /<robot_ns>/odometry/filtered (for position) and
        /<robot_ns>/marvelmind/pose (for heading), and publishes the
        combined estimate on /<robot_ns>/odometry/mixed.

  External output (subscribe to this from your controller/safety/logging):
    /<robot_ns>/odometry/mixed    EKF position + Marvelmind heading,
                                   nav_msgs/Odometry.

Note on consumer wiring
-----------------------
With this design the broken-yaw /<robot_ns>/odometry/filtered topic still
exists (robot_localization publishes it). Downstream v3 consumers that
were previously taking /odometry/filtered should be re-pointed at
/odometry/mixed. Both topics carry nav_msgs/Odometry, so the message
contract is unchanged -- only the topic name moves.

Usage
-----
  ros2 launch tb3_pose_mixer state_estimator.launch.py
  ros2 launch tb3_pose_mixer state_estimator.launch.py robot_ns:=tb3_1
  ros2 launch tb3_pose_mixer state_estimator.launch.py \\
       robot_ns:=tb3_3 sigma_x:=0.020 sigma_y:=0.010 sigma_yaw:=0.060
  # bridge + relay already running on the robot's Pi:
  ros2 launch tb3_pose_mixer state_estimator.launch.py \\
       robot_ns:=tb3_1 launch_relays:=false

Launch-argument defaults preserve the parameter values previously used
in the four-terminal workflow.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('tb3_pose_mixer')
    default_ekf_yaml = os.path.join(pkg_share, 'config', 'ekf_real_20hz.yaml')

    robot_ns        = LaunchConfiguration('robot_ns')
    beacon_mode     = LaunchConfiguration('beacon_mode')
    sigma_x         = LaunchConfiguration('sigma_x')
    sigma_y         = LaunchConfiguration('sigma_y')
    sigma_yaw       = LaunchConfiguration('sigma_yaw')
    gyro_sigma      = LaunchConfiguration('gyro_sigma')
    publish_rate    = LaunchConfiguration('publish_rate')
    ekf_config_file = LaunchConfiguration('ekf_config_file')
    odom_frame      = LaunchConfiguration('odom_frame')
    base_link_frame = LaunchConfiguration('base_link_frame')
    use_sim_time    = LaunchConfiguration('use_sim_time')
    launch_relays   = LaunchConfiguration('launch_relays')

    # Frame defaults: /<robot_ns>/odom and /<robot_ns>/base_footprint
    # (leading slashes match OpenCR's ROS-1-convention frame_ids).
    default_odom_frame = PythonExpression(
        ["'/' + '", robot_ns, "' + '/odom'"])
    default_base_link_frame = PythonExpression(
        ["'/' + '", robot_ns, "' + '/base_footprint'"])

    return LaunchDescription([
        # ── External args ────────────────────────────────────────────────
        DeclareLaunchArgument(
            'robot_ns', default_value='tb3_2',
            description='Robot namespace (tb3_1, tb3_2, tb3_3, ...).'),
        DeclareLaunchArgument(
            'beacon_mode', default_value='paired',
            description="Marvelmind beacon mode: 'paired' or 'single'."),
        DeclareLaunchArgument(
            'sigma_x', default_value='0.0166',
            description='Marvelmind X noise std-dev [m] (Phase 0 measured).'),
        DeclareLaunchArgument(
            'sigma_y', default_value='0.0075',
            description='Marvelmind Y noise std-dev [m] (Phase 0 measured).'),
        DeclareLaunchArgument(
            'sigma_yaw', default_value='0.0520',
            description='Marvelmind yaw noise std-dev [rad] (Phase 0 measured).'),
        DeclareLaunchArgument(
            'gyro_sigma', default_value='0.05',
            description='IMU yaw-rate noise std-dev [rad/s].'),
        DeclareLaunchArgument(
            'publish_rate', default_value='20.0',
            description='Mixer output rate [Hz] (match controller loop).'),
        DeclareLaunchArgument(
            'ekf_config_file', default_value=default_ekf_yaml,
            description='robot_localization EKF parameter file.'),
        DeclareLaunchArgument(
            'odom_frame', default_value=default_odom_frame,
            description='EKF odom_frame parameter (leading slash for OpenCR).'),
        DeclareLaunchArgument(
            'base_link_frame', default_value=default_base_link_frame,
            description='EKF base_link_frame parameter (leading slash).'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use Gazebo /clock (true for sim, false for hardware).'),
        DeclareLaunchArgument(
            'launch_relays', default_value='false',
            description="Start marvelmind_bridge + imu_relay here (true) "
                        "or skip them because they already run elsewhere, "
                        "e.g. locally on the robot's Pi (false)."),

        # ── 1. Marvelmind bridge (raw MM -> /marvelmind/pose, cov fixed)
        #       Skipped if launch_relays:=false (running on the Pi). ──────
        #Node(
        #    package='tb3_pose_mixer',
        #    executable='marvelmind_bridge.py',
        #    name='marvelmind_bridge',
        #    namespace=robot_ns,
        #    output='screen',
        #    condition=IfCondition(launch_relays),
        #    parameters=[{
        #        'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        #        'beacon_mode': beacon_mode,
        #        'sigma_x':     sigma_x,
        #        'sigma_y':     sigma_y,
        #        'sigma_yaw':   sigma_yaw,
        #    }],
        #),

        # ── 2. IMU relay (raw /imu -> /imu_relay, cov fixed)
        #       Skipped if launch_relays:=false (running on the Pi). ──────
        #Node(
        #    package='tb3_pose_mixer',
        #    executable='imu_relay.py',
        #    name='imu_relay',
        #    namespace=robot_ns,
        #    output='screen',
        #    condition=IfCondition(launch_relays),
        #    parameters=[{
        #        'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        #        'gyro_sigma': gyro_sigma,
        #    }],
        #),

        # ── 3. robot_localization EKF (publishes /odometry/filtered) ────
        # No remap. The default /<robot_ns>/odometry/filtered topic is
        # what the EKF will publish. The mixer reads from it directly.
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            namespace=robot_ns,
            output='screen',
            parameters=[
                ekf_config_file,
                {'odom_frame':      odom_frame,
                 'base_link_frame': base_link_frame,
                 'use_sim_time': ParameterValue(use_sim_time,
                                                value_type=bool)},
            ],
        ),

        # ── 4. Pose mixer (EKF position + MM heading -> /odometry/mixed) ─
        Node(
            package='tb3_pose_mixer',
            executable='pose_mixer.py',
            name='pose_mixer',
            namespace=robot_ns,
            output='screen',
            parameters=[{
                'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                'robot_ns':     robot_ns,
                'ekf_topic':    'odometry/filtered',
                'mm_topic':     'marvelmind/pose',
                'out_topic':    'odometry/mixed',
                'publish_rate': publish_rate,
            }],
        ),
    ])
