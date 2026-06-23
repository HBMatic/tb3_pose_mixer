# tb3_pose_mixer

Phase 3A.3 state-estimator stopgap for the `tb3_marvelmind_ekf` pipeline.

Bundles four nodes — Marvelmind bridge, IMU relay, `robot_localization`
EKF, pose mixer — in one launch. The package's output is a wrap-clean
pose published on `/<robot_ns>/odometry/mixed`. Downstream v3 consumers
that previously subscribed to `/odometry/filtered` should be re-pointed
at `/odometry/mixed` — both are `nav_msgs/Odometry`, so the message
contract is unchanged.

## Why this exists

`robot_localization` fuses Marvelmind's absolute heading through a
wrap-blind scalar innovation, which produces intermittent heading
jumps near the ±180° boundary (the "W1" bug confirmed across Phases
2 and 3A). Marvelmind's own heading is clean, and `robot_localization`'s
position fusion is fine. The pose mixer combines EKF position with
Marvelmind heading and publishes the result on a separate topic that
consumers can subscribe to.

This is the **stopgap**. The permanent fix is the custom 5-state EKF
being built in Phase 3B; this package gets removed when that lands.

## External contract

**Inputs** (raw upstream topics — unchanged):

| Topic | Type | Source |
|---|---|---|
| `/<robot_ns>/odom` | `nav_msgs/Odometry` | `turtlebot3_node` |
| `/<robot_ns>/imu` | `sensor_msgs/Imu` | `turtlebot3_node` |
| `/<robot_ns>/marvelmind_pose` | `geometry_msgs/PoseWithCovarianceStamped` | `tb3_beacon_bridge.service` |

**Output**:

| Topic | Type | Carries |
|---|---|---|
| `/<robot_ns>/odometry/mixed` | `nav_msgs/Odometry` | **EKF position + Marvelmind heading** — subscribe to this |
| `/<robot_ns>/odometry/filtered` | `nav_msgs/Odometry` | unchanged robot_localization output (wrap-buggy yaw); ignore in consumers |

## Build

```bash
cd ~/<ws>/src
# copy this folder here (or git clone)
cd ~/<ws>
colcon build --packages-select tb3_pose_mixer
source install/setup.bash
```

## Run

One command replaces the four-terminal workflow:

```bash
ros2 launch tb3_pose_mixer state_estimator.launch.py
# for a different robot:
ros2 launch tb3_pose_mixer state_estimator.launch.py robot_ns:=tb3_1
# overriding noise parameters:
ros2 launch tb3_pose_mixer state_estimator.launch.py \
    robot_ns:=tb3_3 sigma_x:=0.020 sigma_y:=0.010 sigma_yaw:=0.060
```

This brings up:

1. `marvelmind_bridge` — `/<ns>/marvelmind_pose` → `/<ns>/marvelmind/pose`
   (covariance overridden, duplicate stamps dropped).
2. `imu_relay` — `/<ns>/imu` → `/<ns>/imu_relay` (covariance fixed).
3. `robot_localization` EKF — fuses odom + imu_relay + marvelmind/pose,
   publishes `/<ns>/odometry/filtered` (its default).
4. `pose_mixer` — reads `/<ns>/odometry/filtered` (position) and
   `/<ns>/marvelmind/pose` (heading), publishes `/<ns>/odometry/mixed`.

### Launch arguments

| Argument | Default | Notes |
|---|---|---|
| `robot_ns` | `tb3_2` | Robot namespace |
| `beacon_mode` | `paired` | `paired` or `single` |
| `sigma_x` | `0.0166` | MM X noise std-dev [m] (Phase 0) |
| `sigma_y` | `0.0075` | MM Y noise std-dev [m] (Phase 0) |
| `sigma_yaw` | `0.0520` | MM yaw noise std-dev [rad] (Phase 0) |
| `gyro_sigma` | `0.05` | IMU yaw-rate noise std-dev [rad/s] |
| `publish_rate` | `20.0` | Mixer output rate [Hz] |
| `ekf_config_file` | `share/tb3_pose_mixer/config/ekf_real_20hz.yaml` | EKF YAML |
| `odom_frame` | `/<robot_ns>/odom` | Leading slash matches OpenCR convention |
| `base_link_frame` | `/<robot_ns>/base_footprint` | Same |

### Verify

```bash
# Should publish at ~20 Hz with EKF-position + MM-heading
ros2 topic hz   /tb3_2/odometry/mixed
ros2 topic echo --once /tb3_2/odometry/mixed

# The EKF's own output still exists; you just don't use it
ros2 topic hz   /tb3_2/odometry/filtered
```

## Pointing the controller at the mixed topic

### MATLAB lemniscate tracker (`matlab_tracker_diag.m`)

Change one line:

```matlab
% before
ekf_sub = ros2subscriber(node, ['/' ns '/odometry/filtered'], 'nav_msgs/Odometry');
% after
ekf_sub = ros2subscriber(node, ['/' ns '/odometry/mixed'],    'nav_msgs/Odometry');
```

Make sure the launch is up before you start the tracker, so the
initial `receive(ekf_sub, 10)` succeeds.

### `feedback_linearization` ROS node

Add a per-node remap to the existing `Node(...)` block in
`lemniscate_tracking_launch.py`:

```python
Node(
    package    = 'multirobot_localization',
    executable = 'feedback_linearization',
    name       = 'feedback_linearization',
    namespace  = ns,
    parameters = [...],
    remappings = [
        ('odometry/filtered', 'odometry/mixed'),
    ],
    output = 'screen',
),
```

Use relative topic names — the node's `namespace = ns` handles the
prefix. Verify with:

```bash
ros2 node info /tb3_2/feedback_linearization
# subscribers should show .../odometry/mixed
```

## Revert

Stop the launch (`Ctrl-C`). Nothing else to undo:

- The package never touched the upstream Pi-side bridge or
  `turtlebot3_node`.
- Consumer-side: change the MATLAB subscriber line back to
  `/odometry/filtered`, or delete the `remappings=[...]` entry
  from the `feedback_linearization` node block.

When the custom EKF lands in Phase 3B, it replaces this package
wholesale and the contract becomes: `/<ns>/odometry/filtered`
once again, but wrap-clean by construction. Consumer-side topic
names move back to `/filtered`.

## Status

- Validated in Phase 3A.3 on lemniscate and circle trajectories
  (`a3_bypass_run1` lemniscate: 0 heading jumps, RMS 0.228 m;
  `a3_bypass_run2` circle: 0 heading jumps, RMS 0.155 m).

## Known limitations

- Heading is raw Marvelmind yaw at 10 Hz, held between updates.
  Phase 0 stationary σ ≈ 3°, dynamic σ ≈ 3.7°. Fine for
  V = 0.08 m/s lemniscate work; reconsider for tighter loops.
- The yaw covariance in the output is inherited from the underlying
  EKF estimate, not from Marvelmind. Consumers acting on yaw
  covariance specifically should be aware that orientation comes
  from MM, not the EKF.
- The 3A.2 ablation left one unresolved non-boundary jump at
  t ≈ 20.1 s with MM yaw disconnected. The custom EKF (Phase 3B)
  will instrument and resolve it. The stopgap is unaffected because
  the mixer takes MM yaw directly.

## Files

```
tb3_pose_mixer/
├── package.xml
├── CMakeLists.txt
├── README.md
├── config/
│   └── ekf_real_20hz.yaml      EKF parameters (20 Hz, 2D, paired+IMU)
├── launch/
│   └── state_estimator.launch.py
└── scripts/
    ├── pose_mixer.py
    ├── marvelmind_bridge.py
    └── imu_relay.py
```
