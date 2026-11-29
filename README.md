# Autonomous Warehouse Simulation

A ROS 2 and Gazebo project exploring autonomous warehouse material handling with a mobile robot. The robot navigates between warehouse locations, avoids obstacles, picks up a box with a suction end-effector, delivers it to a shelf or drop-off point, and returns to its start area.

## Project goals

- Build and test an autonomous warehouse world with shelves, boxes, aisles, and loading-dock areas.
- Use a mobile manipulator with a wheeled base, controllable arm, and suction end-effector.
- Navigate to selected shelf locations and plan around obstacles.
- Perform pick-and-place tasks and return to the starting area.
- Provide a browser-based control and camera interface that can also be used from a phone.

## Technology

- ROS 2 Jazzy
- Gazebo Harmonic (gz sim)
- Nav2 for navigation experiments
- RViz for ROS visualization and debugging
- Python control and web-interface scripts

## Repository contents

The repository includes the warehouse simulation package and supporting project material, such as starter worlds, robot and suction tests, model files, archives, and project handover documentation. The main task package is **Loading_Dock_Warehouse**. Extract the relevant archive before running its scripts.

## Run the desktop simulation

In Ubuntu or WSL with ROS 2 Jazzy and the required Gazebo dependencies installed:

```bash
cd /mnt/c/Users/edvel/Projects/Autonomous-Warehouse-Simulation
source /opt/ros/jazzy/setup.bash
```

After extracting the Loading Dock Warehouse package, enter its directory and run:

```bash
python3 auto_pick_and_place.py --web --fast --boost --camera-quality hd
```

The simulation command enables the web interface and the HD camera-quality option. Actual camera frame rate and image quality depend on the computer, rendering load, and network connection.

## Open the phone interface

On Windows, from the extracted Loading Dock Warehouse package directory:

```powershell
python warehouse_phone.py --internet
```

Use the address printed by the script to open the interface from a phone on the same reachable network. Network/firewall settings may affect access.

## Current development status

The project has confirmed manual mobile-base movement and basic teleoperation in Gazebo. Work has also covered arm control, suction-gripper integration, automated pick-and-place, Nav2 aisle navigation, and a browser/phone control interface.

The suction attachment and delivery behavior have needed further debugging in prior tests. Nav2 navigation to a back shelf also produced a route/approach issue during testing. Treat autonomous pick-and-place and all shelf routes as experimental until they are verified in the current checkout.

## Next steps

1. Extract the warehouse package and confirm its setup instructions and dependencies.
2. Launch the simulation and test manual base and arm controls.
3. Verify suction attachment, lifting, placement, and return behavior.
4. Re-test each shelf route, including back-shelf approaches, before enabling faster simulation options.
5. Measure camera frame rate and image clarity on both desktop and phone, then tune rendering and streaming settings based on those measurements.

## Project handover

See the included handover guide and conversation record for the project history, design decisions, previous test results, and troubleshooting context.
