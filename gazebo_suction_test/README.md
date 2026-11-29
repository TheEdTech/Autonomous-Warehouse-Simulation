# Empty-world suction robot test — stage 2

## Single-command automatic pickup trial

Stop the old simulation and keyboard-control terminals with Ctrl+C first. In an
Ubuntu terminal run this one line (the prerequisite packages from Start must
already be installed):

```bash
source /opt/ros/jazzy/setup.bash && python3 /mnt/c/Users/edvel/Documents/Codex/2026-11-18/new-chat-2/outputs/gazebo_suction_test/auto_pick_and_place.py
```

It builds the plugin, launches a fresh isolated simulation, starts physics,
approaches the box, positions the cup, waits for confirmed attachment, lifts,
drives to the green platform, lowers, releases and retracts. The script checks
the box's published physical pose: it must rise by at least 6 cm and finally
settle on the second platform. No lift is attempted without attachment status.
On failure it stops with a reason and saves test_logs/trial_result.json and
test_logs/gazebo_trial.log. After either a pass or a failure, Gazebo stays open
and a pause is requested for inspection. It only closes when you close its
window or press Ctrl+C in the automatic-test terminal. A failed trial leaves
the box attached rather than deliberately releasing it in mid-air.

This controlled trial moves the box centre from x=1.10 to x=0.96, toward the front
of its existing platform, while keeping the full 400 mm box supported. This is
necessary for the short arm to reach the top without chassis/platform overlap.
The original test SDF is not changed. It uses analytical IK for this specific
robot, not obstacle-aware general motion planning. Its trajectory positions have
been checked against the actual exported URDF, but the full runtime trial is not
yet verified. Do not use it on real hardware. The current pickup patch also
requests physics-updated arm-link poses and publishes /suction/debug diagnostics.

The runner gives only its own child processes a temporary ROS domain and Gazebo
partition; other teleop terminals will not control this isolated trial. It does
not change your shell settings, ROS installation or original Fusion export.

### Placement correction

The first runtime trial attached and lifted the box but released it around
y=0.63 m instead of the target y=1.20 m. The movement loop previously relied on
wheel odometry, which is not a reliable measurement of actual travel during
skid-steer slip. This controlled test now closes the movement loop using the
robot model pose measured by Gazebo on /test_robot/pose. /odom remains available
for comparison. Before release, it checks the measured rotated box footprint
and its bottom height against the green platform. It refuses to release if that
check fails. Real robot navigation will need localization rather than simulator
ground truth. Failure reports include both positions and a stage trace.

The next runtime trial revealed a 14 cm sideways displacement during the final
in-place turn. The movement loop now steers to correct cross-track error, and
uses a clear backing lane before the final approach. This lets turn drift decay
before reaching the support. A regression test reproduces the recorded displaced
position with simulated wheel slip and turn drift, then checks recovery to the
drop-off approach. The new route still requires a real Gazebo rerun.

The following run exposed an endpoint deadlock: along-lane distance was within
6 mm, but cross-track and heading errors remained, so the old endpoint branch
sent zero velocity indefinitely. In explicitly clear lanes, the test now extends
the lane to straighten, then returns to the waypoint. Platform approaches never
use this extension. The actual recorded stalled pose was checked in the drift
regression. Live stage/position data is written to test_logs/live_progress.json,
and driving progress is printed every five seconds. A new Gazebo run is needed
to verify the full corrected sequence.

### Steering and communication update

Review of the 72-second recording confirmed that the box stays attached while
the base weaves side to side. The accompanying log reported unreachable LAN
addresses in CycloneDDS, followed by a pose-feedback timeout. The test now uses
a per-run CycloneDDS XML selecting loopback and unicast localhost peers; it does
not edit persistent ROS configuration. Steering uses a longer lookahead, lower
angular gain and slower maximum drive speed. Pose and joint subscriptions keep
only the latest sensor sample. Gazebo joint-state publication is limited to
50 Hz, and arm command publication to 20 Hz rather than every callback.

If feedback is late, the base stops immediately and the test waits up to eight
seconds for recovery before failing. It never deliberately drives using stale
poses. Build details are in test_logs/build.log. These changes passed offline
checks, including recovery from recorded offsets in a slip model; actual DDS
startup and Gazebo stability still require a rerun.

Uses ROS 2 Jazzy and Gazebo Harmonic. Reads the existing exported robot from
`/mnt/c/Users/edvel/Downloads/Warehouse_Robot_Suction_Test_description`.
It never changes that source export. A temporary URDF adds Gazebo controllers,
resolves the mesh paths and loads a pose-gated suction attachment plugin. It uses
native Gazebo controllers, not mock hardware.

## Start

Close the earlier RViz joint-slider test with Ctrl+C in its launch terminal.
Close other Gazebo simulations so their topics cannot interfere.

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-teleop-twist-keyboard
source /opt/ros/jazzy/setup.bash
sudo apt install build-essential cmake ros-jazzy-gz-sim-vendor ros-jazzy-gz-plugin-vendor
cd /mnt/c/Users/edvel/Documents/Codex/2026-11-18/new-chat-2/outputs/gazebo_suction_test
cmake -S . -B build && cmake --build build -j2
ros2 launch /mnt/c/Users/edvel/Documents/Codex/2026-11-18/new-chat-2/outputs/gazebo_suction_test/gazebo_suction_test.launch.py
```

If using the downloaded ZIP on another path, keep the launch and SDF together
and launch using the actual launch-file path. The model_dir launch argument can
override the exported-robot directory.

Gazebo starts paused. Verify the robot, one carton, and two low platforms appear.
Press Play. The robot should settle on its wheels and the arm should hold its
initial pose. If it collapses, oscillates, or fails to spawn, stop and capture
the terminal output before testing movement. Controller gains are starting values
and may need runtime tuning.

## Drive in a second Ubuntu terminal

```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.08 -p turn:=0.3 -p key_timeout:=0.5 -p repeat_rate:=10.0
```

Keep that terminal focused. `i`: forward; `,`: reverse; `j` / `l`: turn; `k`: stop.
Stop before closing teleop. This test has no obstacle avoidance.

## Small arm test in a third terminal

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic pub --once /arm/arm_yaw_joint/cmd_pos std_msgs/msg/Float64 '{data: 0.25}'
```

Return to centre:

```bash
ros2 topic pub --once /arm/arm_yaw_joint/cmd_pos std_msgs/msg/Float64 '{data: 0.0}'
```

The same command format supports shoulder_joint, elbow_joint, wrist_pitch_joint,
and wrist_roll_joint. Values are radians. Use small changes first and watch
clearance; no motion planner prevents contact in this stage. Do not run the RViz
joint_state_publisher_gui during this simulation: Gazebo publishes actual joint
states. RViz may be started separately to monitor /robot_description and /joint_states.

## Scene and limits

- 12 x 12 m floor.
- Pickup platform centre (1.1, 0), top 0.15 m.
- 0.4 m cubic box, 1 kg, initially centred at (1.1, 0, 0.35).
- Empty drop-off platform centre (1.1, 1.2), top 0.15 m.
- Base starts at (0, 0, 0.008).
- Approximate robot test masses total 51.3 kg; inertia scales with each mass.
  They are not physical payload or stability validation. CAD's solid-steel
  export total was about 468 kg.
- Native skid-steer drive; wheel radius 0.08 m and separation 0.53 m.
- Low platform heights are chosen for initial reach testing; warehouse pickup
  table heights still need a separate reach check.

## Suction controls

The plugin starts OFF and the box starts detached. First stop the car and position
the cup above the box, facing down. Approach the top slowly using small arm commands.
The 160 mm cup must fit within the box's top, be within 12 mm above the surface
(or at most 5 mm below), and face opposite its normal within about 18 degrees.

In another sourced Ubuntu terminal, monitor:

```bash
ros2 topic echo /suction/attached
```

Enable attachment:

```bash
ros2 topic pub --once /suction/enable std_msgs/msg/Bool '{data: true}'
```

If the pose gate is not satisfied it waits and status remains false. When status
becomes true, lift slowly and visually confirm the box follows. True means the
fixed constraint has been requested in Gazebo; the physical lift is the actual
check. It does not measure vacuum pressure or detect a leaky seal. The box is
attached at its current relative pose; it is never teleported to the cup.

Lower the box onto a support before releasing:

```bash
ros2 topic pub --once /suction/enable std_msgs/msg/Bool '{data: false}'
```

Then move the cup away and verify the box stays on the support. The topic commands
are processed while Gazebo is playing. Do not use the reset button during a grasp;
restart this test instead. Only test_box is supported in this prototype. The
attachment is a simplified fixed constraint: no pressure, load limit, seal leakage,
grip breakaway or automatic target detection is modelled. The pose gate assumes
the unmodified exported suction mesh and the original 400 mm cubic box.

Automated pickup, navigation and obstacle detection are not implemented yet.

Driving and arm motion in the previous version were confirmed by the user.
The new attachment code passed source/launch consistency checks but has not been
compiled or run in Ubuntu from this session. Build errors or pickup behaviour
must be checked there before claiming the suction test has passed.
