# dcs_world

A Python library and CoppeliaSim setup for simulating a fleet of drones that explore and monitor a procedurally generated city grid, coordinated by an external Mission Control application.

> **Note:** This project is under active development. Its structure and APIs may change.

## Table of Contents
- [dcs\_world](#dcs_world)
  - [Table of Contents](#table-of-contents)
  - [Overview](#overview)
  - [Repository Layout](#repository-layout)
  - [Setup](#setup)
    - [Requirements](#requirements)
    - [Installation](#installation)
    - [CoppeliaSim Python Interpreter](#coppeliasim-python-interpreter)
    - [Attaching the Scripts](#attaching-the-scripts)
  - [Running](#running)
    - [Mission Control Menu](#mission-control-menu)
  - [Drone Behavior](#drone-behavior)
    - [Navigation and Obstacle Avoidance](#navigation-and-obstacle-avoidance)
  - [Communication](#communication)
  - [Configuration](#configuration)
  - [Development](#development)
    - [Troubleshooting](#troubleshooting)
  - [Current Limitations](#current-limitations)


## Overview

The system runs as several independent processes that communicate over a ZeroMQ publish/subscribe broker:

```text
┌──────────────────────┐        ┌─────────────────────────────────────────┐
│   Mission Control    │        │               CoppeliaSim               │
│  (terminal menu app) │        │                                         │
│                      │        │  generate_map.py   builds the city      │
│  - robot registry    │        │  base.py           loads/deploys/stores │
│  - mission planning  │        │                    the drones           │
│  - POI registry      │        │  drone.py (x N)    runs each drone's    │
│  - obstacle registry │        │                    control loop         │
└──────────┬───────────┘        │                                         │
           │                    └────────────────────┬────────────────────┘
           │        ┌────────────────────────┐       │
           └────────┤    ZeroMQ broker       ├───────┘
                    │ :5555 (pub) :5556 (sub)│
                    └────────────────────────┘
```

- **`src/dcs_world`** contains the library: robot models, navigation, the world/map model, mission planning and the messaging layer. It has no dependency on CoppeliaSim and can be used on its own.
- **`coppelia/`** contains the scripts attached to objects in CoppeliaSim, the scenes and the drone model. The scripts are thin adapters: they read and write the simulator state and delegate all logic to `dcs_world`.
- **Mission Control** and the **broker** are console entry points of the package.

Both CoppeliaSim and Mission Control generate the map from the same `config/map_config.yaml`, so building IDs and positions match on both sides without being transmitted.

## Repository Layout

```text
dcs_world/
├── config/                      YAML configuration (see "Configuration")
├── coppelia/
│   ├── base.py                  Script for the base object
│   ├── drone.py                 Script for each drone model
│   ├── generate_map.py          Script that builds the map in the scene
│   ├── model/drone.ttm          Drone model loaded by the base at runtime
│   └── scene/
│       ├── dcs_sim.ttt          Main simulation scene
│       ├── drone.ttt            Scene containing a single drone
│       └── base.ttt             Scene containing the base
└── src/dcs_world/
    ├── communication/           ZeroMQ pub/sub layer, messages, serializer, broker
    ├── config/                  YAML configuration loader
    ├── coppelia/                Helpers shared by the CoppeliaSim scripts
    ├── geometry/                Vector3, Position, Pose, Twist
    ├── infrastructure/          Building (with POI status), Obstacle, RoadNetwork
    ├── robot/                   Robot, Drone, GroundRobot
    │   ├── navigation/          Proportional navigation controller with obstacle repulsion
    │   └── utils/               Status enums, A* path planner
    ├── system/                  MissionControl class and the models it keeps of robots/POIs/obstacles
    ├── world/                   Procedural grid map generation
    └── mission_control.py       Mission Control application (entry point)
```

`archive/` folders contain old code kept for reference and are not used.

## Setup

### Requirements

- Python 3.12 or later
- [uv](https://docs.astral.sh/uv/)
- CoppeliaSim 4.10 (Python script support)

### Installation

```bash
git clone https://github.com/FrankJhemuel/dcs_world
cd dcs_world
uv sync
```

This creates `.venv/` and installs `dcs_world` into it in editable mode, so code changes take effect without reinstalling.

### CoppeliaSim Python Interpreter

The CoppeliaSim scripts import `dcs_world`, so CoppeliaSim must run them with the project's virtual environment. Either:

- start CoppeliaSim from a shell where the environment is active:

  ```bash
  source .venv/bin/activate
  ~/path/to/CoppeliaSim/coppeliaSim.sh
  ```

- or set the interpreter permanently in `~/.CoppeliaSim/usrset.txt`:

  ```text
  defaultPython = /absolute/path/to/dcs_world/.venv/bin/python3
  ```

### Attaching the Scripts

CoppeliaSim stores script code inside scene (`.ttt`) and model (`.ttm`) files. To have it run the files from this repository instead of an embedded copy, make each script a stub that includes the file:

```python
#python
include ../drone.py
```

Relative paths are resolved from the scene's folder (`coppelia/scene/`). Use `../base.py` for the base and `../generate_map.py` for the map object.

The drone script must be set in **`coppelia/model/drone.ttm`**, because the base loads drones from that model file at simulation start. Save the model after changing its script.

If the scripts are pasted in instead of included, they must be pasted and saved again after every change.

## Running

Start the components in this order, each in its own terminal:

```bash
# 1. Message broker (must be running before anything else connects)
uv run broker

# 2. Mission Control
uv run mission_control
```

3. Open `coppelia/scene/dcs_sim.ttt` in CoppeliaSim and start the simulation.

On start, the scene generates the map, and the base loads 5 drones (`drone_1` … `drone_5`) in the stored state. The drones announce themselves to Mission Control, which registers them automatically. Mission Control can also be started after the simulation: stored drones repeat their status once per second.

Stopping the simulation removes the generated map and the loaded drones, so the scene is clean for the next run.

### Mission Control Menu

| Option | Action |
|---|---|
| 1 | List registered robots with their status, deployment state, task and battery |
| 2 | Send a single-waypoint exploration task to a drone |
| 3 | Deploy a drone |
| 4 | Store a drone |
| 5 | Plan an exploration mission over the whole map or a custom area |
| 6 | List the points of interest (POIs) found so far |
| 7 | Plan a monitoring mission over the whole map or a custom area |
| 8 | List the ground obstacles detected so far |
| 0 | Exit |

For missions (options 5 and 7), Mission Control divides the area into one region per selected drone, then deploys the drones one at a time with a 5 s stagger and assigns each its task:

- **Exploration:** the drone visits every road intersection in its region, then flies back to its base and is stored.
- **Monitoring:** the drone flies to the intersection closest to its region's center and stays there.

Pressing Enter at the drone prompt selects all drones that are stored and idle.

## Drone Behavior

Each drone keeps three independent states, all reported in its status messages:

| State | Values |
|---|---|
| Deployment | `STORED`, `DEPLOYED`, `RETURNING` |
| Operational status | `IDLE`, `EXECUTING`, `RETURNING`, `CHARGING`, `ERROR` |
| Task status | `IDLE`, `ASSIGNED`, `EXPLORING`, `MONITORING`, `INVESTIGATING`, `PAUSED`, `COMPLETED`, `FAILED` |

Lifecycle:

1. **Stored:** the model is hidden, non-dynamic and not detectable by sensors. A stored drone charges until its battery is full.
2. **Deployed:** the base moves the drone to its deployment point and activates it. That point becomes the drone's home position.
3. **Executing a task:** the drone accepts a task only if it is deployed, not charging, returning or in error, and has enough battery to reach home. Otherwise it rejects the task with a reason.
4. **Low battery:** while executing, the drone continuously compares its charge with the charge needed to fly home (distance × consumption × safety factor + reserve). When it falls below that, the drone reports the task as `FAILED` and flies home.
5. **Exploration completed:** after its last waypoint the drone reports the task as `COMPLETED` and flies home. A monitoring drone stays at its point.
6. **Returned:** the drone switches to `CHARGING` and notifies Mission Control, which requests that the base store it.

Storing a drone in the middle of a task aborts the task and reports it as `FAILED`.

Battery is consumed in proportion to the 3D distance flown.

### Navigation and Obstacle Avoidance

- **Sensing.** Four horizontal disc-type proximity sensors (front, back, left, right, each a 90° fan) and one downward sensor (`prox_below`) are read at 10 Hz.
  - Hits on the drone itself, the ground and roads are ignored.
  - Each hit is stored with the surface normal of what was hit.
  - Points are remembered for 0.5 s, so a sensor that flickers at the edge of its range doesn't make the avoidance jitter. A new hit replaces any remembered point within 0.1 m of it, so a wall seen repeatedly isn't counted several times.
  - Buildings within `DETECTION_RANGE` are reported as possible POIs.
  - The downward sensor is not used for avoidance. It reports ground obstacles the drone flies over as obstacle detections, and roofs below (during a hop) as possible POIs. When descending after a hop (see below), it keeps the drone from landing on something.
- **Potential field.**
  - The drone is pulled toward its target and pushed away from obstacles within `influence_distance`. Both the pull and the push are capped at the drone's maximum speed, so neither can drown out the other. This matters in the 1 m streets between buildings, where both walls are always in range.
  - The push follows the surface normal, i.e. directly off the wall. This keeps a wall seen at a shallow angle from pushing the drone backwards.
  - At a building corner the normal belongs to the face the drone is already past, so it would push the drone straight back and stall it beside the corner. When the drone is more than 45° off the normal, it is pushed away from the hit point instead, turned at most 70° from the normal so it is still pushed off the surface. The drone then rounds the corner.
- **Facing the target.** While travelling, the drone faces its target, so the front sensor looks along the path and sees obstacles ahead, including building corners approached diagonally. Close to the waypoint, it turns to the waypoint's heading.
- **Going around.** When an obstacle is between the drone and its target, a sideways push moves the drone along the obstacle's edge.
  - The strength depends on how directly the obstacle blocks the way and how close it is.
  - The side is chosen when the obstacle is first met, as the one closest to the target direction. It is kept while in contact and for `side_hold_time` after, so a sensor briefly losing the obstacle at a corner doesn't flip it.
  - The drone switches sides only if the chosen side leads clearly away from the target, and at most once per obstacle. With several weak obstacles in view (for example a wall and another drone), the direction of the combined push swings, and switching every time made the drone flip back and forth in place.
- **Hopping over when really stuck.** The drone climbs over obstacles only if it is truly stuck: it has moved less than `stuck_min_displacement` (turning counts as moving) for `stuck_time`, or it has gone around for `go_around_timeout` without getting closer. It then hops over what trapped it:
  1. climbs in place to `escape_altitude`, above the buildings
  2. flies at that altitude to the nearest road intersection that brings it at least half a block closer to the target, or to the target itself if that is nearer
  3. descends to the target's altitude and carries on normally, so its sensors see the buildings again for the rest of the way

  Intersections are clear on the generated map: buildings sit in the middle of the blocks and ground obstacles part-way along the roads. As a precaution, an intersection near an obstacle the drone saw on its way is not used.

  If the downward sensor sees something below while descending (for example another drone hovering there), the drone does not land on it. Above an intersection, it climbs back and hops to the next intersection or to the target. Above the target, it accepts the target as reached from there. Nothing in the map reaches the escape altitude, so the hop always succeeds.

The same navigation is used for exploration, monitoring and returning to base. All of these parameters are set in `config/nav_controller_config.yaml`.

Mission Control plans exploration and monitoring waypoints at `cruise_altitude` (1.0 m), below the roofs so the side sensors see the buildings.

## Communication

Messages are Python dataclasses serialized as JSON and exchanged through the broker. Subscribers can use wildcard topics (`drone_*.status`). See [`src/dcs_world/communication/README.md`](src/dcs_world/communication/README.md) for details of the messaging layer.

| Topic | Publisher → Subscriber | Message |
|---|---|---|
| `base.deploy` / `base.store` | Mission Control → base | `RobotDeploymentMessage` / `RobotStorageMessage` |
| `base.deploy.response` / `base.store.response` | base → Mission Control | `RobotManagementResponseMessage` |
| `<drone>.reset_pose` | base → drone | `Pose` |
| `<drone>.activate` / `<drone>.deactivate` | base → drone | `RobotActivationMessage` / `RobotDeactivationMessage` |
| `<drone>.status` | drone → Mission Control | `RobotStatusMessage` |
| `<drone>.explore.request` / `.response` | Mission Control ↔ drone | `ExplorationTaskMessage` / `ExplorationResponseMessage` |
| `<drone>.monitor.request` / `.response` | Mission Control ↔ drone | `MonitoringTaskMessage` / `MonitoringResponseMessage` |
| `<drone>.poi` | drone → Mission Control | `POIMessage` |
| `<drone>.obstacle` | drone → Mission Control | `ObstacleMessage` |
| `<drone>.return.completed` | drone → Mission Control | `RobotReturnCompletedMessage` |

Drones send their status at about 5 Hz while deployed and 1 Hz while stored, and also immediately when activated or deactivated. Each detected building is reported once per drone. Mission Control then checks whether the building is actually a POI. Each detected ground obstacle is also reported once per drone.

Buildings and ground obstacles are identified by their map IDs (`building_<n>`, `obstacle_<n>`), which are also their object names in the scene. Mission Control generates the same map from the same configuration and looks the IDs up there. It keeps the detected obstacles for planning ground robot routes with the A* `PathPlanner`, which treats an obstacle within 0.3 m of a road segment as blocking it.

Drone publishers never use the blocking subscription handshake, so a missing subscriber cannot stall the simulation.

## Configuration

All configuration files are in `config/`. Values not set in a file fall back to the defaults of the corresponding dataclass. Files are looked up in `./config/` first, then in the repository's `config/`.

| File | Used by | Main settings |
|---|---|---|
| `map_config.yaml` | `Map` (CoppeliaSim and Mission Control) | `seed`, grid `rows`/`cols`/`spacing`, building and obstacle probabilities, visual dimensions |
| `building_config.yaml` | `Building` | Probability that a building is a POI, civilian count range, clear time range, collapse probability |
| `drone_config.yaml` | `Drone` | `max_speed`, battery consumption per meter, `battery_reserve`, `return_safety_factor`, `battery_charge_rate` |
| `nav_controller_config.yaml` | `NavigationController`, Mission Control | Speed limits, controller gains, goal tolerances, obstacle influence distance and repulsion gain, hop over obstacles (altitude, stuck detection, timeout), `cruise_altitude` of planned waypoints |

Changing `map_config.yaml` changes the map in both CoppeliaSim and Mission Control. Restart both after editing it.

Constants specific to the simulation, such as the number of drones (`NUM_DRONES` in `coppelia/base.py`) and the sensing and status rates (top of `coppelia/drone.py`), are defined at the top of the scripts.

## Development

```bash
uv add <package>   # add a dependency
uv build           # build the package
```

Project files:

- `pyproject.toml`: package metadata, dependencies, entry points (`broker`, `mission_control`) and build configuration.
- `uv.lock`: resolved dependency versions for reproducible environments.
- `.python-version`: Python version used by the project.
- `src/dcs_world/py.typed`: marks the package as typed for static type checkers.

### Troubleshooting

- **The simulation becomes slow or runs out of memory after crashes.** When CoppeliaSim crashes, the Python processes it started for its scripts keep running. List them with `pgrep -af pythonLauncher.py`. Any whose parent is no longer a running CoppeliaSim can be killed.
- **`include file ... not found`.** The include path is relative to the scene's folder. Check the path, or use an absolute one.
- **`ModuleNotFoundError: dcs_world` inside CoppeliaSim.** CoppeliaSim is not using the project's virtual environment. See "CoppeliaSim Python Interpreter".

## Current Limitations

- The drone can still be trapped, for example in a dead end or by another drone blocking a 1 m street. The hop handles these cases.
- Hop intersections come from the map grid in `map_config.yaml`. They are assumed clear, which holds for generated maps but not for arbitrary obstacles.
- Obstacle points are measured from the physical quadcopter in the scene, while navigation uses the drone's simulated pose. At the current speeds the difference between the two is small.
- Ground robots exist as a model only and are not yet simulated.
- The A* `PathPlanner` is implemented but not yet used for navigation. Drones fly straight to their waypoints.
- Messaging uses plain PUB/SUB with no delivery acknowledgment. A message sent before its subscriber is connected is lost.
