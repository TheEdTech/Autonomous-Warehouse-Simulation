# Compact Warehouse Forklift — first prototype

Custom dimensions for this ROS 2 / Gazebo project, not a manufacturer's standard,
rated commercial forklift, or validated hardware design. Gazebo Harmonic is the
target simulator. The old suction robot is not modified.

## Dimensions

| Feature | Dimension |
| --- | --- |
| Body length / width | 1.20 / 0.70 m |
| Overall length including forks | 2.12 m |
| Overall width including wheels | 0.82 m |
| Fixed mast height | 1.95 m |
| Wheel diameter / wheelbase / track | 0.32 / 0.80 / 0.72 m |
| Each fork, length × width × thickness | 0.80 × 0.09 × 0.035 m |
| Fork centre spacing | 0.26 m |
| Lift joint travel | 0–1.35 m |
| Fork upper surface above floor | 0.075–1.425 m |
| Matching pallet, length × width × height | 0.80 × 0.60 × 0.14 m |
| Box | 0.40 m cube, 1 kg |
| Pallet mass | 6 kg |
| Robot mass used in simulation | 223 kg, estimated |
| Test storage surfaces | 0.50 m and 1.20 m |

The pallet has two longitudinal openings, 0.165 m wide and 0.090 m high.
The fork centres align with these openings. At zero lift the forks have 15 mm
clearance above the bottom deck and 40 mm below the top deck before contact.
The pallet and box are separate dynamic bodies; no attachment or teleporting is
used. The fixed third shelf at 1.90 m is an overhead clearance boundary, not a
reachable storage target. Each storage opening has 0.65 m clear height for the
0.54 m loaded pallet plus an initial 40 mm lifting allowance.

## First test in Gazebo

### One-command automatic placement test (revision 9)

Stop the existing test with Ctrl+C and close its Gazebo window. Run:

```bash
source /opt/ros/jazzy/setup.bash && python3 /mnt/c/Users/edvel/Documents/Codex/2026-11-18/new-chat-2/outputs/forklift_starter/auto_pick_and_place.py
```

The launcher identifies itself as `Forklift trial v9: ADAPTIVE SPEEDS`. It opens a dedicated straight-lane test scene: robot starts at
(-8.00, 2.50), the loaded pallet at (1.30, 2.50), and the shelf at (2.40, 2.50).
This tests physical pickup and second-shelf placement without the turning route
that failed in earlier revisions. The manual launcher continues to load the
original scene. This placement test is not warehouse navigation or perception.

The terminal reports nine stages:

1. Receive measured poses/joints and test the empty lift.
2. Travel empty at up to 6 km/h, slow to 0.18 m/s for the last 0.80 m, then insert into the pickup pallet.
3. Raise and verify both pallet and box lift off the floor.
4. Raise to 1.30 m of lift travel, the same target as manual key **2**.
5. Check the pallet bottom is about 1.26 m high, then insert over the shelf.
6. Lower to 1.205 m travel, the same target as manual key **P**, and verify the
   pallet rests on the 1.20 m shelf with the box supported on it.
7. Reverse until the forks have physically cleared the pallet.
8. Lower the empty forks fully at the faster empty-fork rate.
9. Return empty at up to 8 km/h, brake to stop, and verify the load remains on the second shelf.

No attachment, pose teleporting, timed release, or artificial load movement is
used. Initial object poses are set only when creating the fresh test scene.
The pickup is far enough from the rack to raise the pallet without crossing a
shelf. Placement is blocked unless the entire loaded pallet fits above the
support and below the shelf above. Withdrawal is blocked unless shelf support
is measured. Lowering the empty forks is blocked until they are clear.

The lift uses force PID with a gravity offset. The automatic scene has a 24 � 12 m
floor and a longer approach lane so the cruising targets can be reached before
slowing for pickup. Speed settings are simulation targets, not a universal safe
speed recommendation for a physical warehouse.

| Stage | Target speed |
| --- | --- |
| Empty approach | 6 km/h (1.667 m/s) |
| Final pickup approach | 0.18 m/s |
| Loaded shelf insertion | 0.10 m/s |
| Fork withdrawal | 0.12 m/s |
| Empty return | 8 km/h (2.222 m/s) |
| Loaded fork raising | 0.06 m/s |
| Loaded fork lowering / placement | 0.05 m/s |
| Empty fork raising | 0.18 m/s |
| Empty fork lowering after withdrawal | 0.25 m/s |

The simulator base limit is 10 km/h, wheel velocity limits are 20 rad/s, and
linear acceleration/deceleration is limited to 1.0 m/s�. The prismatic joint
velocity limit is 0.30 m/s. Both command settings and physical limits were updated.
The controller brakes near endpoints; 6/8 km/h applies only in the clear empty
travel portions, not while docking or carrying the elevated pallet.

Lift targets advance by metres per simulation second. Pose timestamps also drive
the measured speed printed in m/s and km/h. If Gazebo runs below a real-time
factor of 1.0, on-screen motion takes longer in wall-clock seconds. That does not
change the configured simulation-unit speeds. Offline acceleration/braking checks
reach the 6 and 8 km/h targets within this lane; actual achieved Gazebo speeds
still need checking from the runtime output.

The simulator remains open with pause requested after success or failure. Close
its window or press Ctrl+C when inspection is complete.

Logs: `test_logs/gazebo_trial.log`, `live_progress.json`, `trial_result.json`, and
`controller_diagnostics.txt` on failure. The test uses temporary per-run ROS and
Gazebo communication settings; ROS 2 Jazzy and `ros_gz_bridge` must be installed.
Offline checks cover all nine stages, geometry, support checks, and rejection of
failed pickup/placement. The complete revision 9 Gazebo physics run has not been
verified on this host.

### Manual test � one command

Stop the automatic test with Ctrl+C and close its Gazebo window first. Run:

```bash
source /opt/ros/jazzy/setup.bash && python3 /mnt/c/Users/edvel/Documents/Codex/2026-11-18/new-chat-2/outputs/forklift_starter/manual_control.py
```

This opens a NEW Gazebo scene, starts the ROS bridge and enables the keyboard in
this same terminal. Do not start Gazebo separately. `control.py` now forwards to
this same manual launcher. If using a downloaded ZIP, substitute the extracted
folder path. Keep all package files together because the launcher imports the
shared simulator/feedback code from `auto_pick_and_place.py`.

| Keys | Action |
| --- | --- |
| W / S | Drive forward / reverse |
| A / D | Turn left / right |
| Q / E | Drive forward while turning left / right |
| Z / C | Reverse while turning left / right |
| R / F | Raise / lower lift target by 5 cm per press |
| G | Lower forks fully |
| H | Hold lift at measured position |
| Space | Stop driving and hold lift |
| + / - | Increase / decrease drive speed, within 0.05�0.40 m/s |
| 1 | Lift travel 0.60 m: first-shelf approach |
| 2 | Lift travel 1.30 m: second-shelf approach |
| P | Lift travel 1.205 m: lower onto second shelf and clear forks |
| X / Ctrl+C | Stop manual control and pause Gazebo for inspection |

Keep keyboard focus in the terminal. Drive commands expire after 0.30 seconds
without a driving key; hold a key to repeat. Lift targets continue smoothly until
reached. Space or H cancels a pending lift target at its measured position.
The initial speed is 0.18 m/s; reduce it for alignment. Start with G, insert the
forks fully under the pallet top deck, then use R to lift about 15 cm. Carry low.
For second-shelf placement: stop outside the shelf, press 2, wait for the lift to
reach 1.30 m, align and drive forward slowly until the entire pallet is over the
shelf, stop, press P, wait for support, then reverse to withdraw. The preset keys
only set lift height; they do not align the robot, move it, or attach the load.

X pauses the simulator and leaves its window open. Close the window or press
Ctrl+C again to end the launcher. Logs are in `manual_logs/gazebo_manual.log` and
`manual_logs/live_progress.json`, separate from automatic-test logs.
The model supports driving and lifting; it has no suction, side shift or tilt.
Syntax and key mapping were checked locally; interactive Gazebo testing is still
required on Ubuntu.

The robot starts facing +X; the pallet is directly ahead at (2.40, 0).
Drive straight and slowly into its channels, stop before the backrest touches
the pallet, then raise by 10–15 cm. Approximate base X for insertion is 1.24 m;
use the side view to confirm alignment instead of driving for a fixed time.
After contact under the top deck, the pallet should rise and carry the box.
Keep the load low when moving. This is the first physical test, not a tested
automatic pick-and-place sequence.

The lift controller uses force-based position feedback. Its prismatic joint has
a 0.30 m/s velocity limit. Controller settings are initial simulation estimates;
they do not validate hydraulics, load capacity or tipping performance.
The base uses a four-wheel differential-drive approximation, rather than the
rear-wheel steering of a conventional forklift. This fits a compact autonomous
mobile robot with a mast. The forks are fixed in spacing; there is no tilt axis.

## Individual commands (standalone Gazebo only)

These commands apply only to a scene started directly with `gz sim` in the same
normal communication environment. The automatic and manual launchers isolate
their scenes; use their controls rather than a separate terminal command.

```bash
# Lift joint target 0.15 m ABOVE its starting position (not absolute world height)
gz topic -t /forklift/lift_cmd -m gz.msgs.Double -p 'data: 0.15'

# Lower to starting position
gz topic -t /forklift/lift_cmd -m gz.msgs.Double -p 'data: 0.0'

# Emergency manual stop command
gz topic -t /forklift/cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0}, angular: {z: 0}'
```

To bridge simulation topics to ROS 2 later, while this world is running:

```bash
ros2 run ros_gz_bridge parameter_bridge \
  '/forklift/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' \
  '/forklift/lift_cmd@std_msgs/msg/Float64]gz.msgs.Double' \
  '/forklift/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
  '/forklift/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model' \
  '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
```

This is not a navigation stack. LiDAR/camera sensors, localization, collision
checking, navigation and multi-robot task allocation are later steps after
manual pallet lifting works.

## Fusion CAD

1. Use the included `ForkliftFusion` subfolder, which contains `ForkliftFusion.py`
   and its matching `cad_geometry.json`.
2. Open Fusion → Utilities → Scripts and Add-Ins → Scripts.
3. Add/select the folder containing `ForkliftFusion.py`, then Run.
4. A NEW design is created containing separate base, mast, four wheels, fork
   carriage and pallet components. Save it as an `.f3d` file in Fusion.

The script uses the same dimensions as the SDF. It creates editable solid bodies
and attempts to apply colours from available appearance libraries. It does not
add CAD assembly joints or overwrite existing designs. A native `.f3d` has not
been exported here, and execution inside Fusion still needs verification.

## RViz geometry preview (optional)

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch /mnt/c/Users/edvel/Documents/Codex/2026-11-18/new-chat-2/outputs/forklift_starter/rviz_view.launch.py
```

Requires `robot_state_publisher`, `joint_state_publisher_gui` and `rviz2`.
This uses joint sliders only, independently from Gazebo. It is not a physics test.
Do not run it as a source of simulated joint feedback alongside the real bridge.

## Included files and checks

`forklift_test.sdf` is the self-contained test world. `forklift_model.sdf` is the
standalone robot, `forklift.urdf` is the matching ROS description, and
`dimensions.json` records dimensions and link geometry. `preview.png` shows the
same geometry, with forks at zero lift. `cad_geometry.json` is the Fusion input.

Files were checked for XML and Python syntax, connected joint structure,
positive inertias, pallet/fork clearance and shelf height/clearance. Gazebo
runtime, Fusion execution and loaded driving are not verified on this host.
