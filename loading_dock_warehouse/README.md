# Custom loading-dock warehouse — Gazebo Harmonic

A custom SDF warehouse based on the selected loading-dock reference: shutters
across the back, packing and wrapping on the left, storage racks on the right,
central staging bays and a broad crossing aisle. This is a first simulation
model with simple coloured geometry, not a photorealistic replica of the image.

## Forklift V2 full warehouse trial

```bash
python3 auto_pick_and_place.py --forklift v2 --web --v2-fast-cruise --camera-quality compact
```

V2 uses the tested two-stage mast, approved V2 aisle speeds and Fast Lift,
including 0.13 m/s shelf insertion/withdrawal. All four shelf levels
are selectable for unoccupied slots. V1 remains the default. Start with
Box 3, Back row, Rack 4, Level 1, Slot 2: this full storage mission passed
live with verified loaded navigation, shelf delivery and return to parking.
Higher-level combined warehouse missions need further verification. See
[the V2 test guide](FORKLIFT_V2_PREVIEW.md) for details and limitations.

Compact streaming uses the same low-resolution camera render rates as
the successful isolated navigation test and keeps Gazebo visible, while
RViz starts with its duplicate camera displays disabled. The terminal
reports the simulation real-time factor every 10 seconds in V2 mode.
Use `balanced` or `hd` to compare higher-resolution camera streams.

The approved V2 warehouse cruise settings are 0.88 m/s unloaded and
0.60 m/s loaded with `--v2-fast-cruise`. Do not change these without a
new speed request. To test the next upgrade in a separate Gazebo world:

```bash
python3 run_forklift_v2_lift_test.py --retrieve-level 1
```

The physical shelf retrieval and dispatch test supports Levels 1-4;
begin with Level 1. The existing warehouse storage mode is unchanged.

All four isolated retrieval trials have now passed. To launch the full
warehouse Store/Retrieve pilot with the three proposed dispatch bays:

```bash
python3 auto_pick_and_place.py --forklift v2 --web --v2-fast-cruise --retrieval --camera-quality compact
```

For the first combined mission choose Retrieve Box, Back row, Rack 4,
Level 1, Slot 1, Dispatch D1. The six loading bays remain available in
Store Box mode. Occupied dispatch bays are reserved until the simulation
is reset. See [the V2 test guide](FORKLIFT_V2_PREVIEW.md) for details.

The retrieval pilot now keeps unselected shelf stock in a single static
collision envelope per slot, with the original visuals. It activates
only the chosen pallet/carton pair with full collision geometry before
pickup. This reduces the physics workload without changing the approved
speeds, cameras or dispatch layout. Verify the real-time factor in Gazebo
after restarting. The latest live sample reached about 0.289x, compared
with about 0.323x in the storage-only run. Retrieval and loaded navigation
to D3 succeeded, but dispatch docking stopped at a 45.6 mm lateral error
(45 mm limit). This remains an experimental pilot, not a completed
warehouse dispatch workflow.

### Experimental appearance-preserving V2 performance profile

The optional `--v2-performance` flag retains the original forklift model,
materials, sensor geometry, physical collision shapes and approved speeds.
It simplifies nonessential warehouse visuals (overhead decorations,
repetitive door slats, pallet stacks and inactive shelf pallet detail),
maintains all aisle/dispatch markings, and uses a 2 ms physics timestep.
Generated world checks show 924 → 507 rendered visuals in storage mode
and 1133 → 620 with retrieval; 310 collision shapes and the navigation
reference map remain identical. Actual real-time-factor improvement
requires a live Gazebo comparison.

First verify Level 1 placement with the new timestep in the isolated test:

```bash
python3 run_forklift_v2_lift_test.py --place-level 1 --physics-step-ms 2
```

Then try the full storage demonstration (add `--retrieval` only for the
experimental Store/Retrieve pilot):

```bash
python3 auto_pick_and_place.py --forklift v2 --web --v2-fast-cruise --v2-performance --camera-quality compact
```

Append `--physics-step-ms 1` to keep the original physics timestep with
the lightweight visuals. Remove `--v2-performance` (and its timestep
override if present) to return to the original scene and physics. The
new runs keep separate logs under `forklift_v2_perf_web_logs`,
`forklift_v2_perf_retrieval_web_logs` or `forklift_v2_2ms_logs`.

## Live LiDAR mapping and fork camera in RViz2

Install SLAM Toolbox and Nav2 in Ubuntu if they are missing.

```bash
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-navigation2
```

From the warehouse folder, run the moving two-box mission and open RViz.

```bash
source /opt/ros/jazzy/setup.bash
python3 auto_pick_and_place.py --two-boxes --rviz
```

The blue LiDAR head sits on a mount above the rear counterweight. Its
simulated 360-degree laser scans the scene at a height of 0.76 m. The mast,
load and low objects can limit what that single scan plane sees. The RGB-D
camera housing is on the moving fork carriage just ahead of the backrest.
It points slightly down so the POV can show the forks and the pallet.
The RGB-only driving camera is fixed to a post beside the mast. Its lens is
about 1.48 m above the floor and looks forward over a box at travel height.

RViz **Live LiDAR Map** displays the occupancy grid generated by SLAM Toolbox
from `/scan` and the forklift's simulation pose. It fills in as the forklift
moves and scans new areas. **Fork Camera POV** and **Driving Camera POV** show
both live views together. The fork depth data remains on
`/forklift/camera/depth_image`. The optional **Warehouse Reference Layout** is a
separate drawing. The **Nav2 Costmap** overlay starts after the first SLAM map arrives and shows
Nav2 obstacle and inflation costs. It needs `ros-jazzy-navigation2`. Toggle the
Costmap display in RViz to inspect the occupancy map on its own. The existing
mission controller continues to drive the forklift.

Check that the terminal says the Gazebo LiDAR and fork camera relay is active
on the mission node. The relay reads Gazebo Transport directly and publishes
the live scans and images from the same ROS node that publishes the RViz
forklift markers. The standard bridge carries control, pose and calibration.
The launcher uses the Gazebo Python bindings in the sourced ROS environment
when available and falls back to the standard bridge otherwise. In a moving
dashboard run, the launcher also sends wheel and lift commands directly over
Gazebo Transport when these bindings are available. ROS still carries pose,
lift feedback, calibration and simulation time through the bridge.
The terminal prints `SENSORS READY` when the launcher receives sensor data,
then `SLAM MAP READY` and
`NAV2 COSTMAP READY` as the corresponding ROS data arrives. Use `--sensor-check`
in place of `--two-boxes --rviz` to keep the forklift parked for troubleshooting.
That mode only scans the area visible from the initial pose. If feeds are
missing, `gazebo_sensor_delivery.txt` in `test_logs/` or `sensor_logs/`
reports whether native Gazebo messages arrive. The main `gazebo_trial.log`
includes Gazebo message counts, ROS publish counts and matched subscribers.
Both dashboard cameras use 320 × 180 frames. The fork camera targets 20 Hz
in simulation time and the driving camera targets 15 Hz (16 Hz and 10 Hz,
respectively, with `--render-backend software`). The log reports the
wall-clock FPS for both cameras as measured in Gazebo and at the ROS relay.
`live_progress.json` records the mission node's receive counts and ROS clock
alongside SLAM and costmap readiness.

The RViz dashboard uses Fast DDS when it is installed and
prints the active ROS middleware at startup. Pass `--ros-middleware system`
to keep the middleware from your shell. A mission prints `MOTION FEEDBACK READY`
after receiving fresh forklift, pallet, box and lift-joint state. Look for
`MOTION COMMANDS | Direct Gazebo Transport` to confirm the native command path
is active. Dashboard
runs also write an `EXTERNAL ROS RECEIVER` line to the run's `gazebo_trial.log`.
It counts scans, both RGB feeds, depth and maps received in a separate process, reports
in-range readings around the full scan, and checks odometry at the scan
timestamp. The parked check reports the forward range over the 20-degree
sector ahead.

The launcher defaults to NVIDIA rendering in this WSL project. Use
`--render-backend software` or `--render-backend system` to select another
backend. Use `--windowed-sensors` to use the original windowed rendering
context in place of headless EGL. In the default split-viewer mode, if the
Gazebo window crashes, the launcher tries reopening it once with software
graphics while the simulation and sensors keep running. After the mission,
Gazebo stays open for
live viewing until you close it or press Ctrl+C.

Add `--rviz-only` to a dashboard run to reduce rendering load. The Gazebo
server continues running physics and the camera with headless EGL, and only
RViz opens. Compare the `RGB wall-clock FPS` entries at the same mission
stage. For tests that use the Gazebo Shapes toolbar to place obstacles, run
with the usual Gazebo window by omitting `--rviz-only`.

## Place a test obstacle in Gazebo

Run `python3 auto_pick_and_place.py --sensor-check` to keep the forklift parked.
Click the cube in the top-left **Shapes** toolbar, move the preview into an
aisle and left-click to place it. Use **Transform Control** to move or rotate
the box, and right-click the box and select **Remove** to delete it.
Place it in view of the LiDAR's 0.76 m scan plane, then watch the scan and
costmap in RViz.

To use a custom Gazebo model, open **⋮ → Resource Spawner**. Add the parent
directory of the model to `GZ_SIM_RESOURCE_PATH` before launching. Each model
folder needs a `model.config` and a `model.sdf` with collision geometry.

## Unloaded Nav2 aisle test

In the warehouse folder, source ROS Jazzy and run the test. Gazebo and RViz
open together.

```bash
source /opt/ros/jazzy/setup.bash
python3 auto_pick_and_place.py --nav2-test
```

1. Leave the aisle clear. Wait for `NAV2 READY`, then press Enter in the
   terminal. The green **Planned Path** in RViz comes from Nav2. The forklift
   drives from (-8.0, 2.5) to the first pickup-route waypoint at (0.3, 2.5).
   A clear run should end with `NAV2 PASS`.
2. Stop that run with Ctrl+C and repeat the same command. After pressing
   Enter, use the Gazebo **Shapes** cube to add an obstacle ahead on the
   straight part of the route, about halfway to the goal. Leave enough aisle
   width for a detour. Watch for a LiDAR return, a costmap obstacle, and a
   changed green path leading to the same goal.

The base costmap uses the warehouse floor and collision geometry. Each
costmap updates obstacles from live LiDAR. Nav2 replans while driving and
waits before retrying when planning or following fails. The dashboard also
shows the independent SLAM map and fork camera. The unloaded test caps its
cruise speed at 0.55 m/s (about 2 km/h). `nav2_logs/gazebo_trial.log` records
the Nav2 node output, and `nav2_logs/trial_result.json` records the achieved
position, planned path count, and peak deviation from the straight aisle.

## Two-box mission with Nav2

```bash
source /opt/ros/jazzy/setup.bash
python3 auto_pick_and_place.py --two-boxes --nav2
```

1. Leave the warehouse clear for the first run. Wait for `NAV2 READY` and
   press Enter. Nav2 uses one goal for each pickup, each loaded trip and the
   final return to the parking bay. Follow the green **Planned Path** as it
   leads to the next approach.
2. At `PRECISION CONTROL`, watch the forklift handle the final alignment,
   pickup, or placement. At each pickup the aisle drive stops facing the
   pallet row with open floor ahead, and precision control handles the
   final translation and turn. For the south slot in the back rack, Nav2
   finishes in the wider rack opening so the loaded forklift can turn with
   clearance before precision alignment at the slot. After placing both
   boxes, the forklift drives to the parking approach. Precision control
   finishes parking and the mission prints the final two-box `PASS` message.
3. Restart and place a test obstacle in the pickup or loaded travel path
   before or during travel. Keep the immediate pickup and shelf approaches
   clear during this test. Check that the green path detours toward the same
   goal and the forklift still places both boxes and parks.

This mode limits aisle travel to about 2 km/h empty and 1.4 km/h loaded.
Each costmap switches to the larger footprint after pickup and back to the
unloaded footprint after placement. `NAV2 FOOTPRINT` confirms the change.
The mission checks that the load stays on the forks during Nav2 travel.
If the forklift makes no progress for 16 seconds of simulation time, it
stops and names the blocked aisle leg. Check clearance around obstacles in
RViz. Logs and completed Nav2 legs are in `nav2_mission_logs/`.
Run `--two-boxes --rviz` for the original scripted aisle controller.

Add `--fast` to `--two-boxes --nav2` for up to 3.2 km/h empty and 2.2 km/h
loaded in the aisle, with loaded lift rates of 0.18 m/s up and 0.15 m/s down.
The 0.25 m / 0.25 rad Nav2 goal checker and unconstrained shelf/parking goals remain
unchanged. Pickup goals now select a clear north or south approach based on
the measured starting position, avoiding the old forced north-side arrival
when travelling from the south (as seen on Box 3). The reference layout
must permit the staging pose and nominal docking sweep. The global costmap
prefers a clear goal pose, but does not veto the entire future docking sweep
while the forklift is far away. If neither reference-feasible goal passes
that global footprint check, the nearer one is submitted to Nav2 as a
candidate only: Nav2 still has to plan and follow a collision-checked route.
The measured arrival and fresh local costmap must pass the full docking
clearance checks before precision movement. The default precision controller selects one clear staging
segment on the actual pallet/shelf centreline, then turns towards the
load. It preserves the measured longitudinal position when possible
instead of chasing a tiny coordinate error with multiple pivots. It
checks the swept empty/loaded footprint against the static layout and
fresh local costmap; stale data or blocked clearance stops movement.

For the constrained back-row racks (-3, -6, -9, +6 and +9), Nav2 now
delivers the loaded forklift to the wide opening rather than attempting
a diagonal turn beside the inner racks. The measured base travels on a
checked straight corridor axis to the selected shelf, then aligns in
place. The whole reference sweep is checked up front; the next 2 m of
the moving path are checked against the fresh rolling local costmap.
If arrival is off-axis, a short checked alignment is made in the opening.
An obstruction, missing costmap updates or lost progress stops movement. After placement, the
unloaded forklift follows the corridor back to the wide opening before
Nav2 resumes the return/next pickup. Look for `REAR AISLE` in the terminal.
The other back-row and front-row goals are unchanged.

After lifting, the controller verifies the pallet and box, removes the
lifted models from the static floor map, confirms the loaded footprint,
and checks forward clearance. A clear lead-in hands control back to Nav2
from the pickup pose without mandatory reversing. If forward clearance
is blocked, it uses a checked straight withdrawal only if that path is
clear. If both are blocked, it stops. Shelf placement still requires
straight fork withdrawal and load-support verification.

Logs identify `PICKUP HANDOFF`, `CENTRELINE APPROACH`, `DOCKING ALIGNED`,
`DIRECT DEPARTURE` or `CLEARANCE FALLBACK` so a recorded mission is easier
to diagnose. Use `--legacy-handling` with the regular Nav2 command if you
need an exact comparison with the earlier positioning and withdrawal
behavior, including the original fixed north-side pickup goals. Nav2 progress logs
also show measured yaw and commanded angular rate. The new sequence needs live Gazebo verification; the reference
charging corner can obstruct the first slot of front rack 1 at Level 1.

For a higher-speed trial, first confirm Box 3 using the previous fast
profile, then restart with the optional experimental boost:

```bash
python3 auto_pick_and_place.py --web --fast
python3 auto_pick_and_place.py --web --fast --boost
```

The two commands are separate runs. `--boost` requires `--fast` and Nav2.
All values below are simulation-time command limits, not measured
real-world or wall-clock speeds.

| Operation | Fast (m/s) | Boost (m/s) |
| --- | ---: | ---: |
| Nav2 empty cruise / return | 0.88 | 1.10 |
| Nav2 loaded cruise | 0.60 | 0.72 |
| Precision approach | 0.45 | 0.50 |
| Pallet entry | 0.22 | 0.24 |
| Loaded pickup withdrawal | 0.22 | 0.25 |
| Shelf insertion | 0.08 | 0.09 |
| Shelf withdrawal | 0.10 | 0.12 |
| Empty lift up / down | 0.23 / 0.30 | 0.26 / 0.30 |
| Loaded lift up / down | 0.18 / 0.15 | 0.20 / 0.17 |

Braking, angular caps, obstacle checks, lift limits and verified pallet
support checks remain in force. Omit `--boost` to return to the earlier
speed settings. If a motion fails, inspect the recorded stop reason
before attempting another mission. Boost requires live Gazebo verification.
If a withdrawal is required, the fast profile uses up to 0.22 m/s and
brakes before the aisle drive (0.25 m/s in boost). Normal clear floor
pickup departs directly; shelf withdrawal remains mandatory.
The faster Nav2 controller follows curves for smaller heading changes and
can pivot for sharper ones. Fork entry and shelf withdrawal use the
precision speeds. A docking stop reports lateral and heading error.

### Turbo simulated aisle cruise (experimental)

After verifying a complete Boost mission, try:

```bash
python3 auto_pick_and_place.py --web --fast --boost --turbo --camera-quality hd
```

Turbo keeps the Boost precision, lift, turning, braking, collision checks
and load verification settings. It increases only the Nav2 aisle cruise
targets to 1.30 m/s unloaded and 0.85 m/s loaded (4.68 and 3.06 km/h
respectively, in simulation time). Obstacle and curvature regulation may
command lower speeds. This is an experimental Gazebo-only profile, not
a setting validated for a physical forklift. Omit `--turbo` to return to Boost.
Observe the unloaded aisle travel first, then verify a complete
pickup/place/return mission with normal obstacle checking before relying
on the new profile.

## Warehouse Control browser dashboard

```bash
source /opt/ros/jazzy/setup.bash
python3 auto_pick_and_place.py --web --fast
```

Open [http://localhost:8765](http://localhost:8765) in a browser on the same
machine. Once the forklift is ready, tap a box on the pickup map. Box numbers
match the numbered floor bays in Gazebo. Choose **Front** or **Back**, tap
a numbered rack, and select an available level and slot. Press **Start mission**
to send the job. The driving and fork camera views and mission progress stay
visible as the forklift picks, places, and returns to park.

Keep the simulator open to send another job. A verified placement updates
the station and shelf grid for the rest of the run. Restarting the simulator
restores the original inventory. A mission error stops further dispatch and
leaves the simulator open for inspection. The terminal and
`web_logs/gazebo_trial.log` report motion failures. Use Ctrl+C to end the run.
Add `--rviz-only` when you want RViz and the browser without the separate
Gazebo viewer.

### Open Warehouse Control on a phone

1. Start the browser dashboard in Ubuntu with the command above.
2. Put the phone and Windows PC on the same trusted Wi-Fi network. Open
   Windows PowerShell in this project folder and run
   `python warehouse_phone.py`.
3. In the phone browser, open the URL PowerShell prints. Log in with
   username `forklift` and the temporary password shown in PowerShell.
   Use **Dispatch** to choose a job or **Cameras** to see both live views.

The phone connection uses local HTTP. Keep it on a trusted network and
press Ctrl+C in PowerShell when finished. Each relay launch generates a new
password. If the PC has several network adapters, use
`python warehouse_phone.py --address <Windows-Wi-Fi-IPv4>` to select the
Wi-Fi address shown by `ipconfig`. If Windows asks about network access,
allow the relay on private networks only.

### Share live cameras with guests

With the Ubuntu simulation and Windows phone relay running, open the PC
dashboard or sign in on the Android operator app. Select **Share live view**,
choose **Same Wi-Fi network**, a duration (1–240 minutes), and create the QR code. A guest on the same
trusted Wi-Fi can scan it with their phone camera, enter their name, and
watch both live cameras and mission progress in their browser. Guests do not
need the Android app or the operator password, and cannot submit missions
or manage invitations.

**Connected devices** shows dashboard operators and named guest sessions,
their inferred device type, online status and connection times. This is
not a list of all phones on the Wi-Fi network. Disconnect a guest to end
that session; while the invitation remains active they can use it to join
again. Revoking or replacing the QR code ends every guest session associated
with it. Sessions also end when the invitation expires or the relay stops.
The relay uses local HTTP, so do not expose it to the internet or use an
untrusted Wi-Fi network. The Android app loads the updated dashboard;
no new APK installation is necessary.

### Internet guest viewing (optional)

For a remote demonstration, use a temporary Cloudflare Quick Tunnel. Install
the official Windows connector once in **PowerShell**, then reopen PowerShell:

```powershell
winget install --id Cloudflare.cloudflared --exact
cloudflared --version
```

If WinGet is unavailable, use the Windows download from
https://developers.cloudflare.com/tunnel/downloads/ and place the executable
on PATH, or pass its full path with `--cloudflared`.

Start the Ubuntu dashboard as usual (`python3 auto_pick_and_place.py --web --fast`).
In Windows PowerShell, from this project folder, run:

```powershell
python warehouse_phone.py --internet
```

Wait for **INTERNET VIEWER READY**. Open the same operator website or Android
app on your private Wi-Fi. In **Share live view**, select **Internet (any
network) · HTTPS**, choose an expiry and create the QR code. A guest may use
mobile data or any other internet connection. Send them the link or let them
scan the QR. The operator device itself must still use the private dashboard.

The internet tunnel targets a separate, loopback-only guest server. It never
exposes operator routes, the LAN relay, ROS2 topics or Gazebo controls. Guest
cookies are Secure and HttpOnly for HTTPS invitations. Revoke the invitation
to end every guest session, or disconnect an individual guest. Each
invitation supports up to 16 named viewer sessions; disconnect unused
sessions if the list is full. Individual guests may rejoin while the
invitation is still valid. The QR is invalidated if the tunnel closes or
changes address. Wi-Fi invitations remain available independently.

The Quick Tunnel is temporary and intended for demonstrations, with no
guaranteed uptime. The public hostname changes when the tunnel restarts.
The PC must remain powered on, online and running the simulation and
relay. Camera bandwidth and refresh rate depend on the connections.
Cloudflare relays the guest traffic; only share with trusted recipients
and avoid sharing private camera content. Do not port-forward the Windows
operator relay or the ROS dashboard. Press Ctrl+C in the relay's PowerShell
window to stop both LAN and internet access. If the tunnel fails to start,
check its messages and continue using the Wi-Fi option. Some networks block
tunnel connections. Existing Cloudflare configuration files can interfere
with Quick Tunnel startup; see the provider's Quick Tunnel documentation:
https://developers.cloudflare.com/tunnel/get-started/quick-tunnels/.

### Warehouse Control for Android

The Android app uses the same dashboard and supports Android 8.0 and later.
Keep the Ubuntu dashboard and the Windows phone relay running, then open
**Warehouse Control** on your phone. Enter the phone URL and temporary
password from PowerShell and tap **Connect**. The app saves the PC address
for your next visit. Start the relay on the same trusted Wi-Fi as your phone.

The Android source is in `android/`. Open that folder in Android Studio
with Android SDK 35 and JDK 17. Build a debug APK with Android Studio or
with Gradle 8.9 and `gradle :app:assembleDebug`.

## Current rack layout - only the middle shelf removed

The four original front bays have been restored at X=11.5 m, Y=-9, -6, -3 and
8 m. Only the separate middle bay at Y=2.5 m is removed. The resulting 8.6 m
opening between the Y=-3 and Y=8 bays gives access to the rear aisle.
The seven rear/right racks remain at X=16.2 m, with their partly stocked and
empty shelf spaces retained. There are 11 racks in total, all green with blue
posts. The front bays also use mixed stock rather than being filled completely.

The middle crossing passage X=9.8-15.6 m, Y=-1.7-6.7 m and the longitudinal rear
approach corridor X=12.1-15.6 m, Y=-11-11 m were checked against static collision
geometry. The physical aisle between front/rear rack edges is 3.75 m wide.

Each rack remains 2.40 m long and 0.95 m deep, with support surfaces at 0.50,
1.20, 1.90 and 2.60 m. The frame is 3.10 m tall. The two lower levels are tested
handling heights; upper levels provide background storage. The 32 rear-row
cartons are preserved. Restored front bays add 16 cartons, for 48 in total.
`world_layout.json` lists occupied/empty slots and coordinates. Destination
selection is available in the scripted trial below; sensor-based autonomous
navigation remains a later step.

## One-command warehouse pick and place

Close existing Gazebo/keyboard sessions, then run from this directory in Ubuntu/WSL:

```bash
source /opt/ros/jazzy/setup.bash
python3 auto_pick_and_place.py
```

This opens a fresh copy of the same warehouse, picks load 6 at (3,-3), and places
it on the empty centre of the back-row rack at (16.2,0), second level (1.20 m).
It carries the load low, uses the middle passage, raises before shelf insertion,
lowers onto the shelf, withdraws, then lowers the empty forks. The robot stops
clear of the rack; it does not return to start in this first warehouse trial.
Gazebo stays open, paused, on success or failure. Close its window or press
Ctrl+C in this terminal to finish inspection. Ctrl+C also interrupts motion.

To use a different side or front-row destination on the next fresh trial:

```bash
python3 auto_pick_and_place.py --pickup 1 --row front --level 2
```

| Option | Meaning |
| --- | --- |
| `--pickup 1`, `2`, `3` | Loading-door side, at X=3,-7,-2 and Y=8 |
| `--pickup 4`, `5`, `6` | Opposite side, at X=-7,-2,3 and Y=-3 |
| `--row back` | Back-row rack at (16.2,0), through the middle opening |
| `--row front` | Front-row rack at (11.5,-3) |
| `--level 1` / `--level 2` | Shelf surface 0.50 / 1.20 m |
| `--plan-only` | Print selected load and route without launching ROS/Gazebo |

The script uses known coordinates and measured model/joint feedback. It does
not detect boxes with a camera, select arbitrary new shelf bays, or avoid new
obstacles. It preserves all scene positions and handles the pallet through
physical fork contact, without attaching or teleporting the load. Travel caps
are 8 km/h (2.22 m/s) empty and 6 km/h (1.67 m/s) loaded. Acceleration is
gradual and the robot slows before each waypoint, turn and docking approach;
short legs may finish before reaching the cruise cap. Terminal progress shows
commanded and measured km/h. Pickup, shelf insertion and withdrawal remain
slow at 0.12, 0.08 and 0.10 m/s. Loaded lifting/lowering remains
0.06/0.05 m/s; empty lifting/lowering is 0.18/0.25 m/s.

Pickup is accepted only after both the pallet and box rise. Placement is accepted
only after the full pallet is above the empty space, rests at shelf height, and
remains supported after fork withdrawal. Stale feedback, route drift, shifted
loads, lift failure and failed docking stop the trial. Results are saved to
`test_logs/trial_result.json`, ongoing feedback to `live_progress.json`, and
Gazebo/bridge messages to `gazebo_trial.log` in the same folder.

Version 6 changes the wheel-contact model, rather than increasing pivot commands
again. Tyre visuals, wheel radius, robot mass/inertia, joint axes and the pallet
are preserved. Each tyre uses a spherical collision approximation with the
friction direction fixed along its axle, lower lateral friction and lateral
force-dependent slip. Longitudinal traction stays higher. This permits the
sideways contact motion needed for the four-wheel skid-steer base to pivot.
The wheel contact approximation follows the general approach in Gazebo's
[skid-steer example](https://github.com/gazebosim/gz-sim/blob/main/examples/worlds/diff_drive_skid.sdf).
It is a simulation approximation, not a new steering joint or an industrial
forklift tyre model. Visual width stays 0.82 m; the conservative spherical
collision width is 1.04 m, included in the offline route-clearance checks.

Before a pivot, the controller now verifies measured linear/angular stopping.
It calculates recovery headings after braking, avoiding a heading calculated
while the base is still moving. This replaces the short fixed pause that could
end before braking completed. `wheel_speeds_rad_s` is included in result logs
along with model motion and turn feedback for further diagnosis.
Both body motion and lifting still come from wheel/fork physics: no base pose
updates, load attachments or teleportation are used. Pickup is accepted only
after both the pallet and box have physically risen.

Version 5 removed the startup empty-lift exercise and skips pivot settling when
the robot is already facing its departure direction. Empty/loaded travel
acceleration is now 0.85/0.50 m/s2, within the existing drive acceleration limit.
Pivot caps are 0.45 rad/s empty and 0.35 rad/s loaded. Minimum turning commands
increase adaptively when measured rotation stalls, with the existing drive
angular-acceleration limit and predictive braking smoothing the turn. Final
heading verification remains enabled. Turn settling pauses are shorter.
`observed_real_time_factor` records simulation seconds per wall-clock second;
the turning progress display includes this value to identify simulator slowdown.
The 8/6 km/h cruise caps, loaded lift rates and precise docking speeds remain.

Version 4 corrected the waypoint miss that prevented pickup after the turn fix.
Large heading errors now invoke the measured pivot controller instead of
waiting at zero forward speed for a weak steering command. Cruise braking uses
stopping distance, with a small terminal approach speed instead of the former
exponential crawl. Successful pivots do not consume the driving-progress
watchdog, and repeated nonconverging corrections are bounded. Alignment retries
stay in the clear area between pickup loads. Result files include
`navigation_feedback` with target distance, lateral error and heading error.
The back-row route now goes directly through the Y=0 middle opening, removing
two turns and the former out-and-back detour through Y=2.5.

The turning
controller applies a minimum command outside the heading tolerance, coasts and
brakes near the target, and keeps angular-rate estimates across repeated pose
samples. Terminal output includes turn error and commanded/measured angular
speed; `turn_feedback` in the result records the final turn state. The minimum
turn command is only used during pivots in clear space. Pallet docking alignment
checks, slow insertion and the 8/6 km/h cruise limits remain in place.

Route/controller and geometry checks run offline on Windows. Gazebo contact
physics and skid-steer handling must be verified by running this trial in WSL.

## Pickup rows - three movable loads on each side

All three front staging loads beside the loading doors are now the same working
pallet-and-box type. Three matching pickups have been added on the opposite side
of the central lane. All six have dynamic physics, the 0.80 x 0.60 m pallet,
40 cm box and the same mass/collision properties as the verified pickup.

| Row | Pallet/box centres (X, Y), metres |
| --- | --- |
| Loading-door side | (-7, 8), (-2, 8), (3, 8) |
| Opposite side | (-7, -3), (-2, -3), (3, -3) |

The original primary pickup keeps names `pallet` and `test_box`. The others have
suffixes `_02` through `_06`. Model names, positions and sides are recorded under
`pickup_stations` in `world_layout.json`. Three larger display loads remain in
the back staging row at Y=10.5 m. The front pickup rows have no overlapping static
display loads. Matching yellow outlines mark all six pickup positions.

The forklift starts at (-8, 2.5) m. This step updates the pickup rows; automatic
pickup selection and warehouse navigation will be added separately.

## Open the world

No upload, compilation, Fuel models or mesh downloads are required. The world
is self-contained: `warehouse_world.sdf` embeds all geometry and the forklift.
From this directory, run in Ubuntu/WSL:

```bash
source /opt/ros/jazzy/setup.bash
gz sim -r warehouse_world.sdf
```

Keep the checked-out `loading_dock_warehouse/` directory together if you want
its Python manual launcher or world generator. Gazebo's File > Open can also
open the SDF.

The building has an open front and no opaque roof panels so the camera can
inspect the interior. Roof beams, ducts, pipes and light fittings are included.
The initial camera looks toward the loading docks from inside the front corner.
`world_preview.png` is an offline render of the actual geometry with the near
wall and ceiling details hidden for visibility; it is not a Gazebo screenshot.

## Drive the forklift manually

Close a separately opened Gazebo world before running this command from this
directory; it starts its own fresh warehouse scene and ROS bridge:

```bash
source /opt/ros/jazzy/setup.bash && python3 manual_control.py
```

Keep keyboard focus in the terminal:

| Key | Action |
| --- | --- |
| W / S | Forward / reverse |
| A / D | Turn left / right |
| Q / E | Forward with a turn |
| Z / C | Reverse with a turn |
| R / F | Raise / lower the lift target by 5 cm |
| Space | Stop driving and hold the measured lift position |
| G / H | Lower fully / hold lift |
| + / - | Adjust manual drive speed, 0.05–0.40 m/s |
| 1 / 2 | Approach height for the 0.50 / 1.20 m shelves |
| P | Second-shelf placement and withdrawal height |
| X | Stop and pause for inspection |

Close the window or press Ctrl+C to finish inspection. The launcher requires
ROS 2 Jazzy and `ros_gz_bridge`, as used in the working forklift test. It reuses
the same force-controlled robot and keyboard mapping. The copied helper module
is `warehouse_support.py`; it must stay beside the manual launcher.

## Layout and items

| Area | Placement |
| --- | --- |
| Interior | 36 × 28 m, 8 m wall height |
| Loading docks | Four along Y=14 m; one visually open |
| Trailer and apron | Outside the open dock |
| Packing benches | Left wall, X about −16 m |
| Wrapping machine | Left rear corner |
| Storage racks | Front X=11.5 m and rear X=16.2 m; only middle bay removed |
| Staging loads | Central rear bays |
| Charging/maintenance | Front right |
| Forklift start | (−8, 2.5) m, facing +X |
| Movable pickup loads | Three on each side; six matching pallet/box pairs |
| Delivery shelves | Empty lower bays across the rear/right row |
| Functional shelf surfaces | 0.50 and 1.20 m |

There are six movable pallets, each carrying one 40 cm box. Other stock is static scenery.
Pickup rows are on both sides of the central lane. Rear shelf bays are accessible through the middle opening.
Inventory and coordinates are recorded in `world_layout.json`.

Background detail includes empty pallet stacks, a pallet jack, coloured bins,
packing computers, tape rolls, a tool trolley, a wall clock, notices, high-vis
vests, a personnel door, fire extinguishers, dock controls, cable reels, bollards,
traffic cones, floor lane markings and overhead services. Major structures and
obstacles have collision geometry; thin signs, lights and floor markings are
visual-only to reduce physics load. Dock shutters, chargers, pallet jack and
wrapping machine are fixed decorative objects, not actuated equipment.

This package provides the world, manual controls and a scripted single-load
warehouse trial. Sensor-based navigation, obstacle detection, task allocation
and multi-robot coordination remain later steps. The working isolated forklift
tests remain separate from this warehouse package.

## Edit and rebuild

Edit `build_world.py` and run:

```bash
python3 build_world.py
```

It reads local `robot_assets.sdf` and writes `warehouse_world.sdf` and
`world_layout.json`. It uses only Python's standard library. Close and reopen
Gazebo to see regenerated changes. Models have descriptive entity names and can
also be repositioned using Gazebo's transform tools.

XML/Python syntax, model names, joint references, self-contained resources,
manual feedback preparation and docking clearances were checked offline.
Gazebo rendering, GUI layout and interactive physics still need verification
on Ubuntu. If performance is low, ceiling services and purely decorative items
can be reduced in the generator before adding navigation sensors.


## HD dashboard camera profile (experimental)

The existing default economy profile remains the low-load 320 x 180
PNG snapshot mode. The HD profile requests both cameras at 1280 x 720
and 30 frames per simulation second, using continuous JPEG streams on
the local website and the authenticated Android Wi-Fi relay. A balanced
854 x 480 / 30 profile is available for slower systems. These are target
rendering settings, not a guaranteed wall-clock FPS. The dashboard labels
each feed with the measured encoded source FPS.

Install the optional JPEG encoder in the Ubuntu ROS environment once:

```bash
sudo apt install python3-pil
python3 auto_pick_and_place.py --web --fast --boost --camera-quality hd
```

Try `--camera-quality balanced` if HD reduces the simulation real-time
factor; omit the option for the original baseline. The Android app loads
the same dashboard; restart the updated Windows `warehouse_phone.py`
relay as well. No new APK is required. The QR read-only guest pages keep
their existing snapshot API for bandwidth and access isolation.

### Experimental HD60 profile

```bash
python3 auto_pick_and_place.py --web --fast --boost --camera-quality hd60
```

HD60 requests 1280 x 720 at 60 frames per simulation second on both
cameras. When native Gazebo sensor bindings are available, RGB samples go
straight to the bounded JPEG workers, avoiding the 25 Hz ROS relay timer.
LiDAR, depth and ROS image publication retain the existing relay cadence.
If native bindings are unavailable, the dashboard continues using the ROS
bridge. Check the measured source FPS on each camera; 60 FPS is a target,
not a guarantee. If the simulation slows down or LiDAR/SLAM becomes unreliable,
return to `--camera-quality hd` while investigating the cause.

### Low-latency phone camera mode

Restart the Windows relay and refresh the phone dashboard:

```powershell
python warehouse_phone.py --internet
```

The default `--camera-mode smooth` now sends only the newest frame for each
camera, at up to 20 requests per second, adapting to the measured source FPS.
It resizes HD images to approximately 480p on Windows and compresses them
once per distinct frame, leaving the desktop HD stream and Gazebo sensor
settings unchanged. The browser does not queue video history or download
unchanged frames repeatedly. Windows requires Pillow for this mode
(`python -m pip install Pillow`).

Use `--camera-mode hd` to retain the original resolution with latest-frame
delivery, or `--camera-mode stream` for the original full MJPEG behavior.
These settings apply to the authenticated phone operator dashboard; guest
viewer access and its existing snapshot behavior are unchanged.

Smooth and HD modes use one bounded, reconnecting background feed per camera
on Windows, capped at 20 FPS upstream. The phone receives cached latest
frames without making a new WSL request for every image. Each phone browser
request waits up to half a second for the next distinct frame, waking as soon
as it arrives rather than waiting for a fixed polling interval. On a brief outage,
the last frame remains visible for up to eight seconds with a clear
reconnecting/waiting label; it is never marked live while stale. Restart
both the Ubuntu simulator and Windows relay to activate the complete update.
If the simulator itself delivers few frames, try the existing `balanced`
rendering profile to compare actual source FPS.

Encoding runs off the mission callback in two bounded latest-frame
workers; older unencoded frames are discarded. Streams have bounded
capacity and stop when the camera is stale. Physical mission control,
obstacle checking, sensor depth/calibration and the original speed
profiles are unchanged. MJPEG is the first, compatible streaming stage;
WebRTC/H.264 and hardware encoding are future work after a measured
Gazebo performance test.

## Simulation performance mode

Keep the 720p camera resolution and the same robot/navigation speed profile,
but reduce rendering and duplicate presentation work:

```bash
python3 auto_pick_and_place.py --web --fast --boost --camera-quality hd --performance
```

This explicitly requests 30 simulated FPS rather than 60, runs Gazebo
headlessly, and opens RViz with the LiDAR map, Nav2 costmap, TF, and planned
path still enabled. RViz's two camera displays start disabled and its
display rate is set to 15 FPS. Both camera feeds remain available on
the desktop browser and the phone. When available, native Gazebo bindings
feed the existing JPEG encoder directly; ROS sensor publishing continues
unchanged. The original world, collision geometry, physics, sensor
configuration (apart from the selected camera profile), and motion
controllers are unchanged.

The terminal periodically reports the observed simulation real-time factor
(1.0x means simulated and wall-clock time advance equally). Compare against
the same mission stage before optimization, together with the camera
wall-clock FPS in `web_logs/gazebo_trial.log`. Use `--camera-quality hd60`
with `--performance` to compare the 60 FPS simulation target, or remove
`--performance` to restore the normal Gazebo and RViz windows. To place
obstacles interactively using Gazebo's GUI, use the normal viewer mode.
