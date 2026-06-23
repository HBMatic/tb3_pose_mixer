#!/usr/bin/env python3
"""
marvelmind_bridge.py

Bridges the existing tb3_beacon_bridge.service output to a v3-compliant
/{ns}/marvelmind/pose topic.

WHY THIS NODE EXISTS
====================
The Pi-side `tb3_beacon_bridge.service` publishes /{ns}/marvelmind_pose with:
  - Correct message type (PoseWithCovarianceStamped) and frame_id (map)
  - Correct QoS (Reliable)
  - HARDCODED covariance values that overstate noise by orders of magnitude
    (e.g. position variance 0.045 m^2 -> sigma=21cm, when actual is ~1cm)
  - Topic name with underscore (marvelmind_pose) instead of v3 spec slash
    (marvelmind/pose)

This node is a thin remapper that:
  1. Renames the topic to v3-compliant form
  2. Overrides covariance with measured values from Phase 0 characterization
  3. Drops messages with duplicate timestamps (inverse-architecture USB pipeline
     occasionally produces duplicate-stamped packets that corrupt the EKF queue)
  4. Optionally throttles to a target rate
  5. Optionally unwraps yaw across the ±π boundary (E5 wrap-fix experiment)

The original Pi-side bridge is left untouched. This is the lego piece that
makes its output v3-compliant without invasive changes to the Pi.

INVERSE ARCHITECTURE
====================
Mobile beacon -> USB cable -> Raspberry Pi (runs Marvelmind driver locally)
The Pi computes position and publishes via tb3_beacon_bridge.service.
This node runs on the host (or anywhere downstream) and remaps the output.

PARAMETERS
==========
  beacon_mode    'paired' or 'single'        default: 'paired'
                  Single mode forces yaw covariance to 1e6 (ignored)

  sigma_x        Position X noise [m]         default: 0.017
  sigma_y        Position Y noise [m]         default: 0.008
  sigma_yaw      Yaw noise [rad]              default: 0.052
                  These should come from Phase 0 stationary characterization.

  output_rate    Throttle rate [Hz]           default: 0.0 (no throttling)
                  Set > 0 to enable rate-limiting. Useful if upstream produces
                  bursts. The duplicate-timestamp drop happens regardless of
                  this setting.

  drop_duplicate_stamps   bool                default: true
                  Drop messages whose stamp matches the previous message's stamp.
                  This must stay true for the inverse-architecture pipeline.

  unwrap_yaw     bool                         default: false
                  E5 experiment: maintain an unbounded yaw accumulator and
                  re-encode the published quaternion from it. Combined with
                  pose0_differential=true in the EKF config, this avoids the
                  ±π wrap discontinuity. Leave false for normal operation.

TOPICS
======
Subscribes:  marvelmind_pose             (from tb3_beacon_bridge.service)
Publishes:   marvelmind/pose             (v3-compliant)
Both relative to the node's namespace (e.g. /tb3_2/).
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped


# Covariance entry indices for a 6x6 row-major matrix flattened to 36 floats.
# State order: x, y, z, roll, pitch, yaw
COV_XX     = 0    # position x variance
COV_YY     = 7    # position y variance
COV_ZZ     = 14   # position z variance
COV_RR     = 21   # roll variance
COV_PP     = 28   # pitch variance
COV_YAWYAW = 35   # yaw variance

# Sentinel value used to tell the EKF "ignore this dimension"
IGNORE_VARIANCE = 1e6


class MarvelmindBridge(Node):
    def __init__(self):
        super().__init__('marvelmind_bridge')

        # ── Parameters ────────────────────────────────────────────────────
        self.declare_parameter('beacon_mode', 'paired')
        self.declare_parameter('sigma_x', 0.017)
        self.declare_parameter('sigma_y', 0.008)
        self.declare_parameter('sigma_yaw', 0.052)
        self.declare_parameter('output_rate', 0.0)
        self.declare_parameter('drop_duplicate_stamps', True)
        self.declare_parameter('unwrap_yaw', False)

        mode      = self.get_parameter('beacon_mode').value
        sigma_x   = float(self.get_parameter('sigma_x').value)
        sigma_y   = float(self.get_parameter('sigma_y').value)
        sigma_yaw = float(self.get_parameter('sigma_yaw').value)
        rate      = float(self.get_parameter('output_rate').value)
        self._drop_duplicates = bool(
            self.get_parameter('drop_duplicate_stamps').value)
        self._unwrap_yaw = bool(self.get_parameter('unwrap_yaw').value)

        if mode not in ('paired', 'single'):
            raise ValueError(
                f"beacon_mode must be 'paired' or 'single', got '{mode}'")

        # Precompute variance values to inject into every outgoing message.
        # In single mode the lower-address beacon provides only x,y -- yaw is
        # not observable from a single beacon, so set yaw variance to "ignore".
        self._var_x   = sigma_x ** 2
        self._var_y   = sigma_y ** 2
        if mode == 'paired':
            self._var_yaw = sigma_yaw ** 2
        else:
            self._var_yaw = IGNORE_VARIANCE

        # ── State for duplicate-timestamp detection ───────────────────────
        self._last_stamp = None
        self._latest_msg = None

        # ── State for yaw unwrapping (E5) ─────────────────────────────────
        # _last_yaw_raw is the most recent decoded wrapped yaw, in (-π, π].
        # _yaw_accumulated is the unbounded running yaw — grows past ±π by
        # adding the shortest angular delta between consecutive samples.
        self._last_yaw_raw    = None
        self._yaw_accumulated = 0.0

        # ── QoS (updated from Section 11.2 of GT Lab v3 manual) ──────────
        # Publisher MUST stay RELIABLE: robot_localization subscribes
        # 'marvelmind/pose' as a pose source with RELIABLE QoS and would not
        # match a BEST_EFFORT publisher.
        pub_qos = QoSProfile(
            reliability = ReliabilityPolicy.RELIABLE,
            history     = HistoryPolicy.KEEP_LAST,
            depth       = 10,
        )
        # Subscription to the raw beacon stream is BEST_EFFORT: matches both
        # RELIABLE and BEST_EFFORT upstream publishers, and avoids WiFi
        # retransmissions of stale ~10 Hz Marvelmind samples.
        sub_qos = QoSProfile(
            reliability = ReliabilityPolicy.BEST_EFFORT,
            history     = HistoryPolicy.KEEP_LAST,
            depth       = 5,
        )

        # ── Publishers and subscribers ────────────────────────────────────
        # Topic names are RELATIVE so they pick up the launch namespace:
        #   /{ns}/marvelmind_pose -> /{ns}/marvelmind/pose
        self._pub = self.create_publisher(
            PoseWithCovarianceStamped, 'marvelmind/pose', pub_qos)

        self._sub = self.create_subscription(
            PoseWithCovarianceStamped,
            'marvelmind_pose',
            self._on_input,
            sub_qos,
        )

        # ── Optional output rate timer ────────────────────────────────────
        if rate > 0.0:
            self._timer = self.create_timer(1.0 / rate, self._on_timer)
            self._mode_str = f'throttled @ {rate} Hz'
        else:
            self._timer = None
            self._mode_str = 'pass-through (no throttle)'

        # ── Status ────────────────────────────────────────────────────────
        unwrap_str = 'ON (E5 experiment)' if self._unwrap_yaw else 'OFF'
        self.get_logger().info(
            f'marvelmind_bridge ready: mode={mode}, '
            f'sigma_x={sigma_x:.4f} m, sigma_y={sigma_y:.4f} m, '
            f'sigma_yaw={sigma_yaw:.4f} rad ({self._mode_str}), '
            f'yaw_unwrap={unwrap_str}'
        )
        if self._unwrap_yaw:
            self.get_logger().warn(
                'yaw_unwrap=true: published quaternion is re-encoded from an '
                'unbounded yaw accumulator. Use with pose0_differential=true '
                'in the EKF config (see E5 in Phase 2 Diagnostic Manual V2).'
            )

        # Internal counters for sanity logging.
        self._count_in        = 0
        self._count_out       = 0
        self._count_duplicate = 0

        # Periodic stats log (every 10 seconds).
        self.create_timer(10.0, self._log_stats)

    # ── Input handling ────────────────────────────────────────────────────

    def _on_input(self, msg: PoseWithCovarianceStamped):
        """Handle each incoming Marvelmind pose message."""
        self._count_in += 1

        # Drop duplicate timestamps. The inverse-architecture USB pipeline
        # occasionally publishes the same packet twice with identical stamps,
        # which corrupts robot_localization's time-ordered measurement queue.
        if self._drop_duplicates:
            stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            if stamp == self._last_stamp:
                self._count_duplicate += 1
                return
            self._last_stamp = stamp

        # E5: apply yaw unwrap on every fresh input (not on duplicates) to keep
        # the accumulator continuous. We mutate msg.pose.pose.orientation in place.
        if self._unwrap_yaw:
            self._apply_yaw_unwrap(msg)

        if self._timer is None:
            # Pass-through mode: republish immediately with overridden covariance.
            self._publish_with_overridden_covariance(msg)
        else:
            # Throttle mode: cache the latest, timer will republish at fixed rate.
            self._latest_msg = msg

    def _on_timer(self):
        """Throttle-mode timer callback: publish the most recent cached message."""
        if self._latest_msg is None:
            return
        self._publish_with_overridden_covariance(self._latest_msg)
        self._latest_msg = None  # avoid republishing stale data

    # ── Yaw unwrap (E5) ───────────────────────────────────────────────────

    def _apply_yaw_unwrap(self, msg: PoseWithCovarianceStamped):
        """
        Replace msg.pose.pose.orientation with a quaternion built from the
        unbounded accumulated yaw, rather than from the wrapped upstream value.

        How it helps: when raw MM yaw flips from +179° to -179° at the wrap
        boundary, the *upstream* quaternion's q.w and q.z components also flip
        sign. The EKF (even in differential mode) sees an apparent ~350°
        rotation. By rebuilding the quaternion from the unwrapped accumulator,
        we ensure q.w and q.z transition smoothly across that boundary, and
        the EKF computes the correct small delta.

        Note: the quaternion itself is still a wrapped representation. After
        720° of accumulated rotation it returns to (q.w=1, q.z=0). The wrap
        problem is shifted from a 180° period to a 360° period, which the
        EKF's differential mode can handle without producing visible jumps.
        """
        q = msg.pose.pose.orientation

        # Decode wrapped yaw from upstream quaternion (Z-axis rotation).
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw_raw = math.atan2(siny_cosp, cosy_cosp)

        # Update the unbounded accumulator using the shortest angular delta.
        if self._last_yaw_raw is None:
            self._yaw_accumulated = yaw_raw
        else:
            delta = yaw_raw - self._last_yaw_raw
            if delta > math.pi:
                delta -= 2.0 * math.pi
            elif delta < -math.pi:
                delta += 2.0 * math.pi
            self._yaw_accumulated += delta
        self._last_yaw_raw = yaw_raw

        # Re-encode quaternion from the unbounded yaw. The quaternion math
        # wraps at 720° of accumulator, but the q.w / q.z transitions across
        # the original ±180° boundary are now sign-consistent.
        half = 0.5 * self._yaw_accumulated
        q.w = math.cos(half)
        q.x = 0.0
        q.y = 0.0
        q.z = math.sin(half)

    # ── Publishing ────────────────────────────────────────────────────────

    def _publish_with_overridden_covariance(self, msg: PoseWithCovarianceStamped):
        """
        Republish the message with covariance overridden to measured values.

        We rebuild the covariance entries explicitly per Section 11.2 of the
        GT Lab v3 manual:
          [0]  = sigma_x^2     (position x variance)
          [7]  = sigma_y^2     (position y variance)
          [14] = 1e6           (z, unused in 2D)
          [21] = 1e6           (roll, unused in 2D)
          [28] = 1e6           (pitch, unused in 2D)
          [35] = sigma_yaw^2   (yaw variance, or 1e6 in single mode)
        All other entries: 0.0 (independent dimensions).
        """
        # Build a fresh 36-entry covariance array.
        new_cov = [0.0] * 36
        new_cov[COV_XX]     = self._var_x
        new_cov[COV_YY]     = self._var_y
        new_cov[COV_ZZ]     = IGNORE_VARIANCE
        new_cov[COV_RR]     = IGNORE_VARIANCE
        new_cov[COV_PP]     = IGNORE_VARIANCE
        new_cov[COV_YAWYAW] = self._var_yaw

        # Mutate the message in place, preserving header (timestamp, frame_id)
        # and pose (position, orientation). Only the covariance changes here —
        # orientation has already been mutated by _apply_yaw_unwrap if enabled.
        msg.pose.covariance = new_cov

        self._pub.publish(msg)
        self._count_out += 1

    # ── Diagnostics ───────────────────────────────────────────────────────

    def _log_stats(self):
        """Periodic log of bridge throughput, useful for confirming health."""
        if self._count_in == 0:
            self.get_logger().warn(
                'No messages received from upstream marvelmind_pose in last 10s'
            )
            return

        extra = ''
        if self._unwrap_yaw and self._last_yaw_raw is not None:
            # Useful diagnostic: are we accumulating past ±π? If yaw_accum stays
            # in (-π, π) the unwrap never fired, so the test isn't exercising
            # what it's meant to.
            extra = (f' | yaw_raw={math.degrees(self._last_yaw_raw):+7.1f} deg'
                     f' yaw_acc={math.degrees(self._yaw_accumulated):+8.1f} deg')

        self.get_logger().info(
            f'10s stats: in={self._count_in} out={self._count_out} '
            f'duplicates_dropped={self._count_duplicate}{extra}'
        )
        self._count_in = 0
        self._count_out = 0
        self._count_duplicate = 0


def main(args=None):
    rclpy.init(args=args)
    node = MarvelmindBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
