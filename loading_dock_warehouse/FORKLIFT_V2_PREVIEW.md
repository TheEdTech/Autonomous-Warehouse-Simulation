# Forklift V2: Gazebo visual preview

This separate, static SDF world displays the proposed high-reach forklift
in its retracted travel pose and its raised Level 4 pose, next to a
four-level rack. It is a visual comparison, not an operational robot and
not a validated lift or stability model. The existing warehouse mission
and Forklift V1 have not been changed.

Launch from the Ubuntu / WSL project directory:

```bash
source /opt/ros/jazzy/setup.bash
gz sim -r forklift_v2_preview.sdf
```

Use the standard Gazebo orbit controls to inspect both models and the
Screenshot tool in the viewer to capture the actual render.

To regenerate the preview SDF from the Python source:

```bash
python3 build_forklift_v2_preview.py
```

The scene uses colored primitive geometry only; it has no dependencies on
external models or textures. The blue-ring sensor and camera housings are
visual placeholders. Level 4's shelf surface is 2.60 m, matching the
existing warehouse.

## Stage 1: functional unladen mast test

The separate V2 mechanical test model keeps V1's drivetrain, wheels and
fork dimensions, uses the new yellow/slate body style, and adds a second
force-position-controlled prismatic lift stage. It does not modify V1 or
the main warehouse world. The new body and lift dynamics are provisional
simulation models, not real forklift engineering designs.

Close any other simulation to reduce resource contention, then run:

```bash
source /opt/ros/jazzy/setup.bash
python3 run_forklift_v2_lift_test.py
```

The automatic test keeps the base stationary and checks fork-top heights
0.60, 1.30, 2.00 and 2.70 m (approaching the four shelf levels), holding the
highest pose before lowering both stages to rest. It requires live
feedback from both lift joints, the simulation clock and robot base pose.
The automatic test interrupts on unexpected base motion/tilt or stale
feedback; these are simulation regression criteria only. Look for
`V2 STAGE 1 PASS` and the results in
`forklift_v2_logs/lift_test_result.json`.

No load, Nav2, LiDAR, live camera streaming, storage or retrieval missions
are enabled in the first isolated test. The sensor housings are visual
placeholders here.

## Stage 2: loaded mast test

```bash
python3 run_forklift_v2_lift_test.py --loaded
```

The original unladen profile remains **0.18 m/s upward and 0.25 m/s
downward in simulation time**. The first equal-rate loaded trial passed in
Gazebo. The tuned loaded profile requests **0.20 m/s upward and 0.27 m/s
downward** to address the user's observed slight slowdown. Compare the
original loaded profile using `--loaded --same-rate`. The result records
measured average lift speed, movement time, and simulation real-time factor
separately, excluding the final hold at each level.
The loaded test uses the existing dynamic 6 kg pallet and 1 kg carton,
initially aligned over the lowered forks. The reference targets include pallet
deck clearance above all four shelf surfaces, including a 2.78 m fork-top
target at Level 4. The base remains parked; there is no attachment,
teleportation, or shelf insertion yet.

The test checks that the pallet follows the forks and the box stays on it,
and returns the load to the floor. Report:
`forklift_v2_logs/loaded_lift_test_tuned_result.json` (the original
equal-rate report remains `loaded_lift_test_result.json`). A live loaded pass is
required before carrying these rates into the full warehouse. The
wall-clock speed also depends on Gazebo's real-time factor; it is not
guaranteed by the simulated command rate.

The provisional fast loaded lift trial is available separately:

```bash
python3 run_forklift_v2_lift_test.py --loaded --fast-lift
```

It requests 0.25 m/s up and 0.30 m/s down, retaining all load and base
verification checks. The downward target is at the existing simulated
joint velocity limit, which is **not** increased. The successful
0.20/0.27 m/s profile remains the default loaded test. The fast trial
writes `forklift_v2_logs/loaded_lift_test_fast_result.json`.

## Stage 3: physical shelf placement

After the live Fast Lift test passes, run one shelf level at a time, in
ascending order. Start with:

```bash
python3 run_forklift_v2_lift_test.py --place-level 1
```

Then repeat with `--place-level 2`, `--place-level 3`, and
`--place-level 4`, closing each test before starting the next. Each run
starts a new isolated world with one physical floor pallet prealigned over
the forks; it does not move or attach the load artificially.

Sequence: lift off floor, drive at low travel height, stop clear of the
rack, raise to the selected level, insert at up to 0.13 m/s, lower the
load onto the shelf, verify its support, withdraw at precision speed,
lower the empty forks, then return to the start. The validated Fast Lift
rates (0.25 up and 0.30 down) are selected for loaded movement; the
unloaded profile is used after releasing the load. The test guards
base alignment, lift height, stale feedback, and pallet/box support.
The loaded approach remains capped at 0.20 m/s. The empty fork withdrawal
is capped at 0.13 m/s and the unloaded return at 0.26 m/s, after the
first successful Level 1 test. The raised-precision limit remains active
at the revised 0.13 m/s cap for the isolated Gazebo placement test.

Look for `V2 STAGE 3 PASS`, with a separate
`forklift_v2_logs/placement_level_N_result.json` for each run.
No Nav2, sensor streaming, inventory, full warehouse integration or
shelf retrieval is included yet.

## Stage 4: isolated LiDAR, camera and Nav2 navigation

All four physical placement levels passed at 0.13 m/s insertion and
withdrawal and 0.26 m/s unloaded return. Stage 4 keeps that mechanical
prototype and adds the actual LiDAR, RGB-D fork camera and driving
camera in an independent obstacle arena. The real scan origin and its
ROS TF agree; the mast and carriage must remain retracted for aisle
navigation. V1 and the main warehouse remain the defaults.

Start with the parked sensor check:

```bash
python3 auto_pick_and_place.py --forklift v2 --sensor-check
```

Check the live scan, SLAM map and two camera views in RViz. Close that
run and launch the autonomous test:

```bash
python3 auto_pick_and_place.py --forklift v2 --nav2-test
```

Wait for Nav2 readiness and press Enter. The launcher requires the
live sensor data and map before driving. It plans around the central
obstacle to a target 7.5 m from the starting point, verifies a detour
and drives back to start through two southern staging waypoints with
checked static clearances. V2's own visuals are excluded from the GPU
LiDAR scan to avoid self-generated costmap artifacts; external geometry
and physical collisions remain active. It retains Nav2 collision checking and
requires fresh mast and base feedback. This is an unloaded simulation
navigation test, not full warehouse operation. Start at the standard
profile; after it passes live, the existing `--fast`, `--boost` and
`--turbo` profile combinations can be tried separately.

Look for `V2 STAGE 4 PASS` and the report in
`forklift_v2_nav_logs/trial_result.json`. For better camera clarity,
add `--camera-quality hd` (RViz only; website and Android integration
will follow the navigation test). The existing 0.25/0.30 m/s loaded
lift and placement settings remain unchanged.

## Accepted V2 baseline — 30 November 2026

The live Stage 4 Standard-profile obstacle detour and all three return
legs passed. The user approved the observed forward and turning speeds
for future warehouse integration. Preserve the following **simulation-time
command targets**, rather than switching to Turbo by default:

| Function | Accepted target |
| --- | ---: |
| Standard Nav2 aisle cruise (unloaded) | 0.55 m/s (1.98 km/h) |
| Rotate-to-heading angular velocity | 0.48 rad/s |
| Maximum drive angular velocity | 0.50 rad/s |
| Maximum angular acceleration | 0.30 rad/s² |
| Loaded low-height approach (placement test) | 0.20 m/s |
| Loaded lift up / down (Fast Lift) | 0.25 / 0.30 m/s |
| Unloaded lift up / down | 0.18 / 0.25 m/s |
| Shelf insertion / withdrawal | 0.13 / 0.13 m/s |
| Unloaded precision-test repositioning | 0.26 m/s |

The verified navigation run peaked at approximately 2.02 km/h measured
simulation speed, with live LiDAR, SLAM, both camera streams and costmaps
available and the mast retracted. Its recorded final real-time factor was
0.732x; the full warehouse may have a different wall-clock speed. All four
shelf placement tests passed using the above precision settings.

The Standard Nav2 loaded cruise cap (0.40 m/s) is still provisional until
loaded autonomous navigation is tested. The approved baseline is the
Standard profile, not Fast/Boost/Turbo. Keep the V1 launcher available.

## Stage 5: full warehouse integration (experimental)

From Ubuntu/WSL, close any earlier simulator run and launch:

```bash
cd /mnt/c/Users/edvel/Projects/Autonomous-Warehouse-Simulation/loading_dock_warehouse
source /opt/ros/jazzy/setup.bash
python3 auto_pick_and_place.py --forklift v2 --web --camera-quality compact
```

This creates a temporary warehouse with the tested V2 model at the
original parking pose. Existing racks, pallet/box geometry, occupancy,
and the V1 world remain unchanged. The dashboard enables all empty slots
at Levels 1-4. The lift commands use the same Stage 3 two-stage ramp and
precision rates, with elevated travel restricted to explicit insertion
and withdrawal. Nav2 uses the approved Standard course/turn settings.
Do not add `--fast`, `--boost`, or `--turbo` to this first V2 run.

The first integrated HD run reached the same commanded 0.55 m/s unloaded
as the isolated V2 navigation run, but its sampled simulation real-time
factor was approximately 0.153x versus 0.732x in the isolated test. The
`compact` camera profile matches the isolated test's 320 x 180 rendering
workload (fork camera 20 Hz, driving camera 15 Hz), with continuous web
and mobile JPEG streams. Gazebo remains visible; RViz retains its map,
LiDAR and planned path but starts with its duplicate camera displays
disabled and a 15 FPS display rate. V2 prints its real-time factor every
10 seconds. Compare the observed factor in live runs; actual performance
depends on the full warehouse rendering and physics workload. Use
`--camera-quality balanced` or `hd` for higher resolution, or add
`--performance` to omit the Gazebo GUI if further speed is needed.
The motion speeds, lift settings and LiDAR processing are unchanged.

### Optional V2 fast-cruise comparison

```bash
python3 auto_pick_and_place.py --forklift v2 --web --v2-fast-cruise --camera-quality compact
```

This experimental profile increases the unloaded Nav2 cruise target to
0.88 m/s (3.17 km/h) and the loaded aisle cap to 0.60 m/s (2.16 km/h).
The Standard loaded cap remains 0.40 m/s when the flag is omitted. Turning,
lift, local repositioning, precision approach and shelf handling limits
are unchanged. Collision and cost regulation remain enabled, so actual
speed is lower near obstacles and goals. Loaded behavior at the increased speed still
requires live validation. At a 0.29x real-time factor, the unloaded target
translates to roughly 0.255 m/s per wall-clock second rather than 0.16.
Remove `--v2-fast-cruise` to return to Standard. Test this first increment
before considering a further speed increase.

Wait for `V2 WAREHOUSE READY` and open http://localhost:8765. For the
first mission, select Box 3, Back row, Rack 4, Level 1, Slot 2. Observe
pickup, low-height loaded navigation, shelf insertion, support after
release, withdrawal, lowering and return to the parking bay. Do not
start another mission until the first completes. On a stopped trial,
keep the terminal output and `forklift_v2_web_logs/live_progress.json`.
Then repeat with empty slots on Levels 2-4.

The existing Windows phone relay can still be launched separately:

```powershell
cd "C:\Users\edvel\Projects\Autonomous-Warehouse-Simulation\loading_dock_warehouse"
python warehouse_phone.py --internet
```

V1 remains the default when `--forklift v2` is omitted. Offline tests
cover the model copy, existing occupancy, dashboard availability, speed
profile, mast targets and interlocks. The 30 November 2026 Level 1 run
completed its loaded Nav2 leg, shelf delivery and parking at (-8.01, 2.43)
using V2 fast cruise; the user approved the 0.88/0.60 m/s cruise limits.
Keep this profile unchanged unless the user requests another speed change.
The upper-level isolated placement trials were verified previously;
combined warehouse missions at Levels 2-4 remain to be verified.

## Stage 6A: isolated physical shelf retrieval

```bash
python3 run_forklift_v2_lift_test.py --retrieve-level 1
```

The separate test world starts with a movable carton and pallet on the
selected shelf, not the floor. The forklift starts in a green home zone.
It approaches the rack, raises unloaded forks to the insertion height,
enters at 0.13 m/s, raises the pallet clear, and withdraws at 0.13 m/s.
After confirming the entire pallet is outside the rack, it lowers to the
tested travel height, reverses to the blue dispatch zone, deposits the
load physically, withdraws its forks and returns home. Load support,
alignment and joint feedback are checked throughout. There are no
attachments or pose teleports. Existing lift rates and handling speeds
are preserved; this straight-line test does not use Nav2 cruise speeds.

Check for `V2 STAGE 6A PASS`. Close Gazebo using Ctrl+C before testing
`--retrieve-level 2`, `3`, then `4`. Each trial rebuilds its isolated world.
The result is saved under `forklift_v2_logs/retrieval_level_N_result.json`.
All four isolated live retrieval trials passed on 30 November 2026.

## Stage 6B: full warehouse Store / Retrieve pilot

```bash
python3 auto_pick_and_place.py --forklift v2 --web --v2-fast-cruise --retrieval --camera-quality compact
```

The opt-in flag enables the approved layout: D1=(-8,-8), D2=(-3,-8),
D3=(2,-8) in metres, each 2.0 x 1.65 m, with blue visual-only markings.
All 48 initially occupied rack slots receive collidable pallet and carton
geometry compatible with the tested V2 forks, replacing only the original
decorative cartons. Rack structures, pickup bays, parking and V2 speeds
are unchanged. Initial stock uses one parked/static assembly per slot
with the original pallet and carton visuals, and a conservative one-box
collision envelope (48 static models and 48 collision shapes instead of
96 models and 288 collision shapes). On selection, with the forklift
stopped, Gazebo replaces just that assembly with the two original dynamic
entities, at the same shelf poses with full pallet and carton collision
geometry and pose publishers. Physical retrieval begins only after fresh
feedback and support checks. Other stock remains collidable and visually
unchanged.
The pair remains dynamic during subsequent physical transport and delivery.

Open the existing dashboard at http://localhost:8765. The mission type
selector offers Store Box and Retrieve Box. Begin with Retrieve Box,
Back row, Rack 4, Level 1, Slot 1, Dispatch D1. Observe the complete
physical retrieval, low-height load transport, dispatch release, withdrawal
and return to the parking position. The dashboard only marks a source
slot empty and a dispatch bay occupied after physical delivery checks.
Boxes placed by a Store mission are also eligible for retrieval. The
navigation reference map is updated to the measured location after
delivery. The existing Android/phone relay uses the same dashboard.

Dispatch bays stay occupied for the current simulation session; a restart
resets the simulated stock. Persistent inventory and outbound collection
are separate later features. In the initial all-dynamic trial, measured
unloaded motion was 0.875 m/s but the sampled real-time factor fell from
0.323x (storage-only) to 0.034x. On-demand stock brought a sampled live
real-time factor to 0.187x. The further static-envelope consolidation
reduces the parked collision overhead, without changing physics step
size, sensor settings or motion speeds. The latest live envelope run
reached approximately 0.289x real-time factor, activated and retrieved
the shelf load, and completed loaded Nav2 travel toward D3. It stopped at
dispatch docking because the lateral error was 45.6 mm (45 mm limit).
Consequently the full retrieval-to-dispatch-to-home mission is not yet
verified. All 37 offline tests passed. The verified storage demonstration
and independent four-level retrieval trials are the release baseline.
Logs: `forklift_v2_retrieval_web_logs/live_progress.json` and
`gazebo_trial.log`. Omit `--retrieval` to return to the tested storage-only
V2 world and unchanged approved speed profile.
