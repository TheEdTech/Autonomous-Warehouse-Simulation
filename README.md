# Autonomous Warehouse Simulation

**ROS 2 Jazzy · Gazebo Harmonic · Nav2 · RViz · Python · Web/Android**

A simulation-only autonomous warehouse material-handling project. A custom high-reach forklift picks up a physical pallet and box, navigates the warehouse using Nav2, places the load on a selected rack shelf, and returns to its parking bay. A browser-based dispatch dashboard and Android companion interface provide mission selection, progress and two live camera views.

![Warehouse layout](loading_dock_warehouse/world_preview.png)

*Warehouse geometry preview from the earlier model; the current V2 forklift is described below.*

## Highlights

- Custom 36 × 28 m loading-dock warehouse with six pickup stations, eleven four-level rack bays, packing facilities and a parking area.
- Forklift V2 with a physically simulated two-stage mast, four shelf heights (0.50, 1.20, 1.90 and 2.60 m), and compact LiDAR housing.
- Nav2 aisle navigation, live LiDAR/SLAM mapping, costmaps, obstacle avoidance and RViz visualization.
- Physical pallet pickup and placement with measured lift, load-support and position checks; no teleportation during handling.
- Browser and Android mission interface, driving and fork cameras, camera-stream performance profiles, and authenticated phone relay.
- Experimental shelf retrieval with three dispatch bays, session-scoped shelf/dispatch occupancy, and on-demand activation of parked shelf stock.

## Demonstrated results — 30 November 2026

| Capability | Verification |
| --- | --- |
| V2 unloaded and loaded lift | Passed live isolated tests |
| V2 placement at Levels 1–4 | Passed all four live isolated tests |
| V2 obstacle detour and return | Passed live isolated Nav2 test |
| Full warehouse storage at Level 1 | Verified pickup, loaded Nav2 travel, placement and return to parking |
| Shelf retrieval to dispatch, Levels 1–4 | Passed all four live isolated tests |
| Combined warehouse retrieval | Pilot: successfully retrieved and approached dispatch; latest run stopped at a docking alignment limit |
| Offline regression suite | 37 tests passing |

The full warehouse retrieval pilot is not a completed production feature. Upper-level combined warehouse storage/dispatch routes and the latest performance optimizations need further live verification. The software is a student simulation project, not a controller for an industrial forklift.

## Run the verified warehouse demonstration

The active source is in [loading_dock_warehouse](loading_dock_warehouse), not the historical ZIP archives. Use Ubuntu 24.04 or WSL2 with ROS 2 Jazzy, Gazebo Harmonic, the ROS/Gazebo bridge, Nav2, SLAM Toolbox, RViz and Python 3. Install the additional dependencies appropriate to your ROS installation (see the [warehouse setup guide](loading_dock_warehouse/README.md)).

From the repository root:

```bash
cd loading_dock_warehouse
source /opt/ros/jazzy/setup.bash
python3 auto_pick_and_place.py --forklift v2 --web --v2-fast-cruise --camera-quality compact
```

Open **http://localhost:8765** after the readiness message. Select Box 3 → Back row → Rack 4 → Level 1 → Slot 2. Observe pickup, transport, physical shelf placement and parking. Compact mode keeps both web/phone cameras running while RViz's duplicate camera displays start disabled for performance. The original V1 mode is retained.

### Approved V2 simulation speed settings

| Function | Command limit |
| --- | ---: |
| Nav2 empty cruise | 0.88 m/s |
| Nav2 loaded cruise | 0.60 m/s |
| Turning | 0.48 rad/s |
| Loaded precision approach | 0.20 m/s |
| Empty repositioning | 0.26 m/s |
| Shelf insertion / withdrawal | 0.13 m/s |
| Loaded lift / lower | 0.25 / 0.30 m/s |

Actual speeds vary with obstacle regulation and the Gazebo real-time factor. Higher-resolution camera profiles remain available for capable hardware.

### Test shelf retrieval

Run each level separately in the isolated Gazebo world, using levels 1 through 4:

```bash
python3 run_forklift_v2_lift_test.py --retrieve-level 1
```

For the **experimental** combined Store/Retrieve pilot:

```bash
python3 auto_pick_and_place.py --forklift v2 --web --v2-fast-cruise --retrieval --camera-quality compact
```

See the [V2 test guide](loading_dock_warehouse/FORKLIFT_V2_PREVIEW.md) for stage details, known limitations and troubleshooting. Remove `--retrieval` to use the verified storage demonstration.

### Android / phone interface

On Windows, open a separate PowerShell terminal in the repository's `loading_dock_warehouse` directory:

```powershell
python -m pip install Pillow
python warehouse_phone.py
```

Use the address and operator code printed in the terminal to connect on the same Wi-Fi network. The existing Android companion loads the same dashboard; its [source](loading_dock_warehouse/android) and [APK](Warehouse_Control_Android.apk) are included. Optional internet sharing for read-only guest viewers is described in the warehouse guide.

## Project structure

| Path | Purpose |
| --- | --- |
| `loading_dock_warehouse/warehouse_world.sdf` | Warehouse world and physical geometry |
| `loading_dock_warehouse/auto_pick_and_place.py` | Main mission and simulation launcher |
| `loading_dock_warehouse/warehouse_navigation.py` | Nav2 aisle navigation and feedback |
| `loading_dock_warehouse/build_forklift_v2_lift_test.py` | V2 forklift model builder |
| `loading_dock_warehouse/run_forklift_v2_lift_test.py` | Isolated placement and retrieval trials |
| `loading_dock_warehouse/warehouse_retrieval.py` | Experimental shelf and dispatch integration |
| `loading_dock_warehouse/warehouse_dashboard/` | Responsive mission control and live cameras |
| `loading_dock_warehouse/warehouse_phone.py` | Windows phone relay |
| `loading_dock_warehouse/test_*.py` | Offline regression tests |

Run the offline tests from `loading_dock_warehouse`:

```bash
python3 -m unittest discover -p 'test*.py' -v
```

## Documentation

- [Warehouse setup and operation](loading_dock_warehouse/README.md)
- [Forklift V2 design and staged tests](loading_dock_warehouse/FORKLIFT_V2_PREVIEW.md)
- [Historical handover report](Warehouse_Project_Handover_Guide.pdf)

Earlier suction-manipulator experiments and archived starter worlds are retained as project history. This snapshot concludes the current development phase; multi-forklift fleet management and persistent inventory are not implemented.
