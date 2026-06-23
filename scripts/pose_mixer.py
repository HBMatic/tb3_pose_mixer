#!/usr/bin/env python3
"""
pose_mixer.py

Phase 3A.3 stopgap node for the tb3_marvelmind_ekf pipeline.

Publishes a combined nav_msgs/Odometry carrying:
  - POSITION (x, y) from an EKF filtered-odometry topic
  - HEADING (yaw)   from a Marvelmind pose topic

This lets the controller see a wrap-clean heading while the custom EKF is
being built. Marvelmind heading is clean by construction (paired-beacon
geometry); robot_localization's position fusion is fine; only its yaw
fusion is wrap-buggy. Mixing the two gives a usable pose for closed-loop
control without modifying the EKF or the bridge.

This node is purely additive. Removing it does not affect anything else
in the pipeline.

Topic-name parameters (all relative to robot_ns)
------------------------------------------------
  ekf_topic  : EKF position source       default: 'odometry/filtered'
  mm_topic   : Marvelmind heading source default: 'marvelmind/pose'
  out_topic  : Combined output topic     default: 'odometry/mixed'

Two usage patterns
------------------
A) STANDALONE (default) - diagnostic / direct-consumer wiring.
   The node listens on /<ns>/odometry/filtered and publishes
   /<ns>/odometry/mixed. Consumers must subscribe to /odometry/mixed
   (or be remapped to it).

B) BUNDLED - lego-block wiring used by state_estimator.launch.py.
   The EKF node is remapped to publish on /<ns>/odometry/filtered_raw,
   the mixer reads that and publishes on /<ns>/odometry/filtered.
   Downstream consumers see the standard /odometry/filtered topic
   and do not need any wiring changes.

Other parameters
----------------
  robot_ns       : string,  default 'tb3_2'             robot namespace
  publish_rate   : float,   default 20.0                output rate [Hz]
  mm_timeout     : float,   default 0.5                 [s]
  ekf_timeout    : float,   default 0.5                 [s]

If either source goes stale beyond its timeout the mixer stops
publishing and logs a warning rather than emitting a frozen pose.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped


def yaw_from_quat(q):
    """Extract yaw [rad] from a geometry_msgs/Quaternion. Sign-invariant in q."""
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def quat_from_yaw(yaw):
    """Return (x, y, z, w) for a pure-yaw rotation of magnitude yaw [rad]."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class PoseMixer(Node):
    def __init__(self):
        super().__init__('pose_mixer')

        self.declare_parameter('robot_ns', 'tb3_2')
        self.declare_parameter('ekf_topic', 'odometry/filtered')
        self.declare_parameter('mm_topic',  'marvelmind/pose')
        self.declare_parameter('out_topic', 'odometry/mixed')
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('mm_timeout', 0.5)
        self.declare_parameter('ekf_timeout', 0.5)

        ns        = self.get_parameter('robot_ns').value
        ekf_topic = self.get_parameter('ekf_topic').value
        mm_topic  = self.get_parameter('mm_topic').value
        out_topic = self.get_parameter('out_topic').value
        rate      = float(self.get_parameter('publish_rate').value)
        self._mm_timeout  = float(self.get_parameter('mm_timeout').value)
        self._ekf_timeout = float(self.get_parameter('ekf_timeout').value)

        # Subscriptions are BEST_EFFORT: both upstream publishers
        # (robot_localization's odometry/filtered and marvelmind_bridge's
        # marvelmind/pose) are RELIABLE, which matches a BEST_EFFORT reader;
        # the pair then runs without WiFi retransmissions of stale samples.
        sub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        # odometry/mixed feeds the safety monitor, tracker, spawn controller,
        # GUI and MATLAB: keep RELIABLE, but depth 1 — consumers want the
        # newest pose, never a queue of stale ones.
        pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self._ekf_msg   = None
        self._mm_yaw    = None
        self._ekf_stamp = None
        self._mm_stamp  = None

        self._sub_ekf = self.create_subscription(
            Odometry, f'/{ns}/{ekf_topic}', self._ekf_cb, sub_qos)
        self._sub_mm = self.create_subscription(
            PoseWithCovarianceStamped, f'/{ns}/{mm_topic}', self._mm_cb, sub_qos)
        self._pub = self.create_publisher(
            Odometry, f'/{ns}/{out_topic}', pub_qos)

        period = 1.0 / rate if rate > 0 else 0.05
        self._timer = self.create_timer(period, self._publish)

        self._warned_no_ekf    = False
        self._warned_no_mm     = False
        self._warned_stale_ekf = False
        self._warned_stale_mm  = False

        self.get_logger().info(
            f'pose_mixer up. position from /{ns}/{ekf_topic}, '
            f'heading from /{ns}/{mm_topic}, publishing /{ns}/{out_topic} '
            f'at {rate:.1f} Hz.')

    # ---------- callbacks ----------

    def _ekf_cb(self, msg):
        self._ekf_msg = msg
        self._ekf_stamp = self.get_clock().now()
        if self._warned_stale_ekf:
            self.get_logger().info('EKF stream recovered.')
            self._warned_stale_ekf = False

    def _mm_cb(self, msg):
        self._mm_yaw = yaw_from_quat(msg.pose.pose.orientation)
        self._mm_stamp = self.get_clock().now()
        if self._warned_stale_mm:
            self.get_logger().info('Marvelmind stream recovered.')
            self._warned_stale_mm = False

    # ---------- publishing loop ----------

    def _publish(self):
        now = self.get_clock().now()

        if self._ekf_msg is None:
            if not self._warned_no_ekf:
                self.get_logger().warn(
                    'Waiting for first EKF message on input topic...')
                self._warned_no_ekf = True
            return
        if self._mm_yaw is None:
            if not self._warned_no_mm:
                self.get_logger().warn(
                    'Waiting for first Marvelmind pose message...')
                self._warned_no_mm = True
            return

        if self._ekf_stamp is not None:
            ekf_age = (now - self._ekf_stamp).nanoseconds * 1e-9
            if ekf_age > self._ekf_timeout:
                if not self._warned_stale_ekf:
                    self.get_logger().warn(
                        f'EKF stream stale ({ekf_age:.2f}s > '
                        f'{self._ekf_timeout:.2f}s). Suspending mixer output.')
                    self._warned_stale_ekf = True
                return
        if self._mm_stamp is not None:
            mm_age = (now - self._mm_stamp).nanoseconds * 1e-9
            if mm_age > self._mm_timeout:
                if not self._warned_stale_mm:
                    self.get_logger().warn(
                        f'Marvelmind stream stale ({mm_age:.2f}s > '
                        f'{self._mm_timeout:.2f}s). Suspending mixer output.')
                    self._warned_stale_mm = True
                return

        out = Odometry()
        out.header.stamp = now.to_msg()
        out.header.frame_id = self._ekf_msg.header.frame_id
        out.child_frame_id  = self._ekf_msg.child_frame_id

        # Position from EKF
        out.pose.pose.position = self._ekf_msg.pose.pose.position
        # Heading from Marvelmind (pure yaw)
        x, y, z, w = quat_from_yaw(self._mm_yaw)
        out.pose.pose.orientation.x = x
        out.pose.pose.orientation.y = y
        out.pose.pose.orientation.z = z
        out.pose.pose.orientation.w = w
        # Carry EKF covariance and twist as-is. Consumers that act on yaw
        # covariance specifically should be aware orientation is from MM.
        out.pose.covariance = self._ekf_msg.pose.covariance
        out.twist = self._ekf_msg.twist

        self._pub.publish(out)


def main():
    rclpy.init()
    node = PoseMixer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
