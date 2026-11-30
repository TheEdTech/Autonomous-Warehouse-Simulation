# System architecture

This is an educational simulation, not software for controlling physical industrial equipment.

```mermaid
flowchart TD
    Operator[Browser or Android operator] --> Dashboard[Web mission dashboard]
    Dashboard --> Mission[Python mission orchestrator]
    Mission --> Navigation[ROS 2 Nav2]
    Mission --> Handling[Forklift lift and docking]
    Navigation --> Bridge[ROS / Gazebo bridge]
    Handling --> Bridge
    Bridge <--> Simulation[Gazebo Harmonic warehouse]
    Simulation --> Sensors[LiDAR and camera streams]
    Sensors --> Navigation
    Sensors --> Dashboard
    Sensors --> RViz[RViz and SLAM visualization]
```

## Components

| Component | Responsibility |
| --- | --- |
| Gazebo Harmonic | Warehouse, rack geometry, pallets, forklift physics and virtual sensors |
| ROS 2 Jazzy / Nav2 | Bridge interfaces and aisle navigation, with obstacle-aware costmaps |
| SLAM Toolbox / RViz | Mapping and diagnostic visualization |
| Python mission controller | Pickup, loaded travel, shelf alignment, physical placement and return to the parking bay |
| Web dashboard | Mission selection, slot inventory and live camera/progress views |
| Android companion / Windows phone relay | Dashboard access from a phone on a trusted local network |
| Retrieval pilot | Session-scoped shelf inventory and experimental dispatch docking |

## Validation scope

The Level 1 full warehouse storage mission was verified in a live Gazebo run. Isolated V2 lift, four-level placement and retrieval trials and an obstacle detour were verified separately. The combined storage/retrieval pilot still needs full end-to-end dispatch verification; multi-robot fleet coordination and persistent inventory are not implemented. See the [V2 design and test guide](../loading_dock_warehouse/FORKLIFT_V2_PREVIEW.md) for further details.

The offline regression suite can run without an entire ROS/Gazebo simulation:

```bash
cd loading_dock_warehouse
python3 -m unittest discover -p 'test*.py' -v
```
