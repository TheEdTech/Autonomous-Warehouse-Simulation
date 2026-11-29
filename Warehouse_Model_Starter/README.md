# Warehouse Model Starter - reference assets only

This is a clean geometry-and-simulation starting point for a new project,
not the original autonomous control application. It contains the current
loading-dock world, physical forklift, pallet and box geometry, sensors and
a reproducible world generator. It does not contain the mission controller,
website, Android app, remote relay, run logs, or credentials.

## Start in Ubuntu 24.04 with Gazebo Harmonic installed

Open a terminal inside this extracted folder (not the ZIP file):

    export GZ_SIM_RESOURCE_PATH="$PWD:$PWD/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
    gz sim -r "$PWD/warehouse_world.sdf"

This opens the reference warehouse and robot; it does not dispatch a mission.
The OBJ floor label mesh must remain beside the world. On native Linux use
your installed graphics driver, not the original project's WSL D3D12 settings.

## Separate models

The models/ directory contains standard model.config and model.sdf pairs
for the forklift (including the current sensors), pallet, carton and simple
test shelf. With models/ on GZ_SIM_RESOURCE_PATH, the Gazebo resource spawner
can discover the local models. A world with sensor systems enabled is needed
to receive camera/LiDAR messages. The standalone loads have neutral local
poses; set the box's center Z above the pallet deck when assembling a load.
Give each spawned instance a unique model name. The forklift topics still
use the original single-robot names; namespace them before using multiple
robots. No multi-robot system is included.

## Source files

- warehouse_world.sdf: ready-to-open full world.
- robot_assets.sdf: editable library of SDF robot/load/test-shelf definitions.
- build_world.py: procedural warehouse generator.
- warehouse_sensors.py: generator sensor definitions and topic constants.
- warehouse_route.py: dependency-free math/helper module imported by the
  original generator for visible pickup numbering. No ROS mission launcher.
- world_layout.json: current layout, coordinates, rack occupancy and model IDs.
- pickup_bay_labels.obj: local mesh for floor bay labels.
- models/: separately spawnable physical reference components.
- Warehouse_Project_Handover_Guide.pdf: technical context and implementation plan.
- GPT_START_PROMPT.txt: paste into a new GPT conversation with the ZIP and PDF.

To regenerate geometry:

    python3 build_world.py

This overwrites the local world, layout and label mesh in this copy. Keep a
backup; if you change source assets, regenerate the world and separately
refresh any exported stand-alone models you want to use.

All dimensions are in metres and angles in radians in SDF. Model geometry
is an educational simulation, not a certified real forklift. See the PDF
for the current project history, test strategy and design limitations.
