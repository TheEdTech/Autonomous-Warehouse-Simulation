# Warehouse starter — Gazebo Harmonic

Self-contained SDF world: no Fuel downloads, textures, meshes, or ROS packages required.

## Open
Extract this folder, open an Ubuntu terminal in it, and run:

```bash
gz sim warehouse_world.sdf
```

The world starts paused by default. Press Play to enable physics. The six loose pickup boxes are dynamic, with 0.05 kg mass and explicit inertia. Tables, racks, walls and upper-shelf stock are fixed scenery. Painted floor areas have no collisions.

## Layout
- 24 x 22 m floor, perimeter walls and 6 m front entrance.
- Three rack rows at x = -6, 0, +6 m, each with three bays.
- Shelf surfaces at 0.59, 1.39 and 2.19 m. Lower shelves are empty for deliveries.
- Six tables at y = -6 m with one 0.06 m carton each; table surfaces at 0.69 m.
- Three coloured starting pads at y = -9 m.
- Main aisle clear width approximately 4.8 m; rear cross aisle at least 4 m.
- No roof, so the interior stays visible.

## Scope
This is the environment only. Robot models, sensors, ROS bridges, navigation maps, MoveIt configurations, grasping and fleet coordination still need to be added. Starting pads are visual markers, not robots or charging stations. Floor markings do not make robots follow lines.

task_locations.json contains proposed pickup poses, shelf placement centres, robot homes and assignments. Approach poses must be adjusted for the actual robot and tested. Box placement centres assume the same 0.06 m boxes. Build a navigation occupancy map separately; an SDF world is not a Nav2 map.

## Validation
XML structure, unique model names, dynamic-box inertias, and box/table resting heights were checked programmatically. Runtime loading and physics must still be verified in Gazebo; the authoring session could not launch commands inside Ubuntu.


## Gripper fit correction
The six dynamic pickup boxes are now 60 x 60 x 60 mm, 50 g each. Box centres are at z=0.72 m, resting on the existing table surfaces at z=0.69 m. Inertia is 0.00003 kg m^2 on each diagonal. Decorative fixed stock remains unchanged. Fusion inspection found a current finger gap of about 76 mm and a maximum of about 86 mm. This gives geometric approach clearance; grasp execution, friction and payload are not yet tested. Placement coordinates were adjusted for the smaller boxes.
