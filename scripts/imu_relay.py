#!/usr/bin/env python3
"""
imu_relay.py

Fixes the OpenCR IMU's zero-covariance issue.

WHY THIS NODE EXISTS
====================
The TurtleBot3's OpenCR firmware publishes /{ns}/imu with all-zero covariance
matrices:
  orientation_covariance:        all zeros
  angular_velocity_covariance:   all zeros
  linear_acceleration_covariance: all zeros

Zero covariance means "infinitely certain" to a Kalman filter. If the EKF
ingests this directly, it treats every IMU sample as ground truth, which
destabilizes the filter.

This relay subscribes to the raw IMU topic, populates sensible covariance
values, and republishes. The EKF subscribes to the relayed output.

PARAMETERS
==========
  gyro_sigma   Standard deviation of yaw rate noise [rad/s]   default: 0.05
                 This is the diagonal entry of angular_velocity_covariance.
                 OpenCR datasheet suggests ~0.05 rad/s for the gyro.

TOPICS
======
Subscribes:  imu              (raw from turtlebot3_node)
Publishes:   imu_relay        (cleaned, with covariance populated)
Both relative to the node's namespace.

NOTE: This node does NOT strip frame_id leading slashes. The OpenCR publishes
frame_id with a leading slash (e.g. '/tb3_3/imu_link'), which is a ROS 1
convention. The EKF launch file handles this with remappings; this node just
fixes the covariance.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu


# Sentinel for "ignore this field"
IGNORE_VARIANCE = 1e6


class ImuRelay(Node):
    def __init__(self):
        super().__init__('imu_relay')

        self.declare_parameter('gyro_sigma', 0.05)
        gyro_sigma = float(self.get_parameter('gyro_sigma').value)
        self._gyro_var = gyro_sigma ** 2

        # ── QoS ──────────────────────────────────────────────────────────────
        # Publisher MUST stay RELIABLE: robot_localization (backup pipeline)
        # subscribes RELIABLE and a BEST_EFFORT publisher would not match it.
        pub_qos = QoSProfile(
            reliability = ReliabilityPolicy.RELIABLE,
            history     = HistoryPolicy.KEEP_LAST,
            depth       = 10,
        )
        # Subscription is BEST_EFFORT: a RELIABLE publisher (turtlebot3_node)
        # matches a BEST_EFFORT reader, and that pair then runs without
        # retransmissions — stale IMU samples are worthless on WiFi.
        sub_qos = QoSProfile(
            reliability = ReliabilityPolicy.BEST_EFFORT,
            history     = HistoryPolicy.KEEP_LAST,
            depth       = 5,
        )

        # ── Publisher / Subscriber ─────────────────────────────────────────
        # Relative topic names — picks up the launch namespace.
        self._pub = self.create_publisher(Imu, 'imu_relay', pub_qos)
        self._sub = self.create_subscription(Imu, 'imu', self._on_imu, sub_qos)

        # ── Periodic stats log (every 10s) ─────────────────────────────────
        self._count = 0
        self.create_timer(10.0, self._log_stats)

        self.get_logger().info(
            f'imu_relay ready: gyro_sigma={gyro_sigma:.4f} rad/s '
            f'(variance={self._gyro_var:.6f}). '
            f'Orientation and linear acceleration covariance set to ignore.'
        )

    def _on_imu(self, msg: Imu):
        """Replace zero covariances with sensible values, then republish."""

        # Build new 3x3 covariance matrices (9-element flat arrays).
        # The EKF will only fuse angular velocity z (yaw rate), so:
        #   - angular_velocity_covariance: real value on diagonal (we fuse this)
        #   - orientation_covariance:      1e6 on diagonal (we ignore this)
        #   - linear_acceleration_covariance: 1e6 on diagonal (we ignore this)

        # Angular velocity: real noise model
        ang_vel_cov = [
            self._gyro_var, 0.0,            0.0,
            0.0,            self._gyro_var, 0.0,
            0.0,            0.0,            self._gyro_var,
        ]

        # Orientation: ignored (magnetometer unreliable indoors)
        orient_cov = [
            IGNORE_VARIANCE, 0.0,             0.0,
            0.0,             IGNORE_VARIANCE, 0.0,
            0.0,             0.0,             IGNORE_VARIANCE,
        ]

        # Linear acceleration: ignored (we don't use IMU for position)
        lin_acc_cov = [
            IGNORE_VARIANCE, 0.0,             0.0,
            0.0,             IGNORE_VARIANCE, 0.0,
            0.0,             0.0,             IGNORE_VARIANCE,
        ]

        # Mutate in place — preserve everything else (timestamp, data values).
        msg.angular_velocity_covariance    = ang_vel_cov
        msg.orientation_covariance         = orient_cov
        msg.linear_acceleration_covariance = lin_acc_cov

        self._pub.publish(msg)
        self._count += 1

    def _log_stats(self):
        if self._count == 0:
            self.get_logger().warn(
                'No IMU messages received from upstream in last 10s'
            )
            return
        self.get_logger().info(f'10s stats: relayed {self._count} IMU messages')
        self._count = 0


def main(args=None):
    rclpy.init(args=args)
    node = ImuRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
