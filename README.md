# dcs_world

A Python library and CoppeliaSim setup for simulating a fleet of drones that explore and monitor a procedurally generated city grid, and ground robots that clear the buildings found, coordinated by an external Mission Control application.

> **Note:** This project is under active development. Its structure and APIs may change.

## Table of Contents
- [dcs\_world](#dcs_world)
  - [Table of Contents](#table-of-contents)
  - [Overview](#overview)
  - [Presentation Material](#presentation-material)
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
    - [Formation Sweep](#formation-sweep)
    - [Monitoring](#monitoring)
  - [Ground Robots](#ground-robots)
    - [Investigation](#investigation)
    - [Driving](#driving)
    - [The Ground Robot Model](#the-ground-robot-model)
  - [Communication](#communication)
    - [Obstacle Position Estimates](#obstacle-position-estimates)
    - [Map IDs](#map-ids)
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
│  - drone selection   │        │                    the robots           │
│  - monitoring tasks  │        │                                         │
│  - investigations    │        │  drone.py (x N)    runs each drone's    │
│  - POI registry      │        │                    control loop         │
│  - obstacle registry │        │  ground_robot.py   the same for each    │
│                      │        │    (x N)           ground robot         │
└──────────┬───────────┘        │                                         │
           │                    └────────────────────┬────────────────────┘
           │        ┌────────────────────────┐       │
           └────────┤    ZeroMQ broker       ├───────┘
                    │ :5555 (pub) :5556 (sub)│
                    └────────────────────────┘
```

- **`src/dcs_world`** contains the library: robot models, navigation, formation sweeps, monitoring missions, the world/map model, mission planning and the messaging layer. It has no dependency on CoppeliaSim and can be used on its own.
- **`coppelia/`** contains the scripts attached to objects in CoppeliaSim, the scenes and the robot models. The scripts are thin adapters: they read and write the simulator state and delegate all logic to `dcs_world`.
- **Mission Control** and the **broker** are console entry points of the package.

Both CoppeliaSim and Mission Control generate the map from the same `config/map_config.yaml`, so building IDs and positions match on both sides without being transmitted.

## Presentation Material

The [`presentation/`](presentation/) folder explains the project with pictures and short demos. Clone or download the repository, then open the files locally (GitHub shows HTML files as source code).

- [`slides.pptx`](presentation/slides.pptx): the slides for PowerPoint, with editable text, speaker notes and the demos as videos.
- [`index.html`](presentation/index.html): the same slides in a browser, with interactive demos. Arrow keys move, space plays or pauses, F is full screen.
- [`study_guide.html`](presentation/study_guide.html): how everything works in more depth, with the classes, a live demo script, and likely questions with answers.
- [`images/`](presentation/images/) and [`videos/`](presentation/videos/): every diagram (PNG and SVG) and demo (MP4), to use in other slides.

The demos are recorded from the project's robot code in its test simulator, not in CoppeliaSim.

## Repository Layout

```text
dcs_world/
├── config/                      YAML configuration (see "Configuration")
├── coppelia/
│   ├── base.py                  Script for the base object
│   ├── drone.py                 Script for each drone model
│   ├── ground_robot.py          Script for each ground robot model
│   ├── generate_map.py          Script that builds the map in the scene
│   ├── model/                   Models loaded by the base at runtime (drone.ttm, ground_robot.ttm)
│   └── scene/
│       ├── dcs_sim.ttt          Main simulation scene
│       ├── drone.ttt            Scene containing a single drone
│       └── base.ttt             Scene containing the base
├── presentation/                Slides, study guide, diagrams and demo videos
└── src/dcs_world/
    ├── communication/           ZeroMQ pub/sub layer, messages, serializer, broker
    ├── config/                  YAML configuration loader
    ├── coppelia/                Helpers shared by the CoppeliaSim scripts
    ├── geometry/                Vector3, Position, Pose, Twist
    ├── infrastructure/          Building (with POI status), Obstacle, RoadNetwork
    ├── robot/                   Robot, Drone, GroundRobot
    │   ├── formation/           Decentralized formation sweep (row split, formation keeping)
    │   ├── navigation/          Drones: proportional controller with obstacle repulsion.
    │   │                        Ground robots: road navigator, right of way, wheel speeds
    │   └── utils/               Status enums, A* path planner
    ├── system/                  MissionControl class and the models it keeps of robots/POIs/obstacles,
    │                            the deployment queue, the monitoring and the investigation manager
    ├── world/                   Procedural grid map generation
    ├── mission_control.py       Mission Control application (entry point)
    └── mission_log.py           Mission Control's log file and its viewer (entry point)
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

The drone script must be set in **`coppelia/model/drone.ttm`**, because the base loads drones from that model file at simulation start. Save the model after changing its script. The same goes for **`coppelia/model/ground_robot.ttm`**, whose stub includes `../ground_robot.py`; see [The Ground Robot Model](#the-ground-robot-model) for what else that model needs.

If the scripts are pasted in instead of included, they must be pasted and saved again after every change.

## Running

Start the components in this order, each in its own terminal:

```bash
# 1. Message broker (must be running before anything else connects)
uv run broker

# 2. Mission Control
uv run mission_control

# 3. Mission Control's log (optional)
uv run mission_control_logs
```

4. Open `coppelia/scene/dcs_sim.ttt` in CoppeliaSim and start the simulation.

On start, the scene generates the map, and the base loads the drones (`drone_1`, `drone_2`, …) in the stored state, as well as the ground robots (`ground_robot_1`, `ground_robot_2`, …) if their model and the `GroundDeploymentPoint` dummy exist. How many it loads is set by `NUM_DRONES` and `NUM_GROUND_ROBOTS` at the top of `coppelia/base.py`. The robots announce themselves to Mission Control, which registers them automatically. Mission Control can also be started after the simulation: stored drones repeat their status once per second.

In the scene, points of interest (POIs) are green and other buildings are grey. A POI turns blue once the ground robots have cleared it.

Stopping the simulation removes the generated map and the loaded drones, so the scene is clean for the next run.

### Mission Control Menu

The menu has its terminal to itself. Everything that happens in the background (responses from robots, deployments, notices, warnings, and the result of each command) goes to `logs/mission_control.log`. `uv run mission_control_logs` shows the last lines of that file and then follows it live; it can be started and stopped at any time. The file is kept between sessions. At 5 MB a new one is started, and the last three old ones are kept. `uv run mission_control_logs --clear` empties the log and deletes the old ones; this also works while Mission Control is running.

| Option | Action |
|---|---|
| 1 | List registered robots with their status, deployment state, task and battery |
| 2 | List the points of interest (POIs) found so far: open, in progress or cleared (with the civilians found) |
| 3 | List the ground obstacles detected so far: estimated position, its variance, the number of reports, and the distance to the true position |
| 4 | Plan a formation sweep (exploration) over the whole map or a custom area |
| 5 | Send a drone to a single waypoint |
| 6 | Plan a monitoring mission over the whole map or a custom area |
| 7 | Change the number of drones of a monitoring task |
| 8 | End a monitoring task |
| 9 | Send ground robots to investigate POIs |
| 10 | End an investigation |
| 11 | Deploy a robot |
| 12 | Store a robot |
| 0 | Exit |

Option 1 also shows which monitoring task each drone serves and which building each ground robot is assigned to.

**Formation sweep (option 4).** First choose the area. Mission Control then estimates the charge each drone needs for the sweep, for every possible number of drones, and shows a table (example values):

```text
 Drones | Charge needed | Eligible | Ineligible (charge)
 -------+---------------+----------+--------------------
      1 |         71.4% |        2 |        3
      2 |         45.2% |        4 |        1
      3 |         36.0% |        5 |        0
```

- *Charge needed* is the estimate for the longest route a member can get: from the drone's position, through its rows, and back to its base, all along the streets. It is multiplied by `energy_margin` (detours and hops), and `battery_reserve` is added. More drones means fewer rows each, so less charge per drone.
- *Eligible* drones have at least that much charge. *Ineligible (charge)* drones don't.
- Candidates are stored drones that are idle or still charging, and deployed drones that are free for a task. Drones that are returning, in error, or busy are not listed.

Then enter the number of drones. Pressing Enter takes the largest number that has enough eligible drones. Mission Control picks the eligible drones with the most charge, lists the drones left out for charge, deploys the selected drones one at a time farthest start first, and sends each the same sweep task once it is deployed. The drones plan and fly the sweep themselves; see [Formation Sweep](#formation-sweep).

**Deployment.** Drones for every mission go through one deployment queue, which runs in the background so the menu and the monitoring tasks keep running. A drone is deployed at least 5 s after the previous one, once that one is confirmed, and only when no deployed drone (whatever its task, including one landing there) is within `pad_clearance` of the deployment point, or after `pad_clear_timeout`. Each drone gets its task as soon as it is deployed. Drones that are already deployed get their task straight away. A sweep's early drones wait at their start for the others, so this keeps a new drone from appearing inside one still at the deployment point.

**Monitoring (option 6).** First choose the area. Mission Control shows the same kind of table as for a sweep: per number of drones, the charge a drone needs (flying to the farthest station and back above the roofs, times `energy_margin`, plus `battery_reserve`, plus `min_monitor_time` of hovering) and how many drones have it. Then enter the number of drones (Enter = the largest possible). Mission Control creates *Monitoring task <n>*, splits the area into that many stations and keeps them covered from then on. See [Monitoring](#monitoring). Several monitoring tasks can run at once; they never share a drone.

**Modify a monitoring task (option 7).** Lists the monitoring tasks with their area, stations and drones (with charge), then shows the charge table for the chosen task's area. The task's own drones count as eligible. Enter the new number of drones; 0 ends the task.

**End a monitoring task (option 8).** Lists the monitoring tasks, asks for one and a confirmation (y/N). All its drones fly home and are stored, and its drones still waiting for deployment are taken out of the queue.

**Investigate POIs (option 9).** Lists the POIs that are not cleared yet. Choose one (`2`), several (`1,3,5`) or `all`, then the total number of ground robots (Enter = the largest possible: the robots with enough charge for at least one of the buildings, at most one per open side of each building). Mission Control divides the robots over the buildings. Choosing a single building that is already in progress adds robots to it. See [Investigation](#investigation).

**End an investigation (option 10).** Lists the investigations, asks for one and a confirmation (y/N). All its robots drive home. The work done in buildings that are not cleared is kept for the next time.

## Drone Behavior

Each drone keeps three independent states, all reported in its status messages:

| State | Values |
|---|---|
| Deployment | `STORED`, `DEPLOYED`, `RETURNING` |
| Operational status | `IDLE`, `EXECUTING`, `RETURNING`, `CHARGING`, `ERROR` |
| Task status | `IDLE`, `ASSIGNED`, `EXPLORING`, `MONITORING`, `INVESTIGATING`, `PAUSED`, `COMPLETED`, `FAILED` |

Lifecycle:

1. **Stored:** the model is hidden, non-dynamic and not detectable by sensors. Storing puts the drone back at the base's deployment point, even if it was stored mid-flight. A stored drone charges until its battery is full.
2. **Deployed:** the base moves the drone to its deployment point and activates it. That point becomes the drone's home position. A drone that was still charging stops charging and is ready for a task.
3. **Executing a task:** the drone accepts a task only if it is deployed, not charging, returning or in error, and has enough battery to reach home. Otherwise it rejects the task with a reason.
4. **Low battery:** while executing, the drone continuously compares its charge with the charge needed to fly home (distance × consumption × safety factor + reserve). When it falls below that, the drone reports the task as `FAILED` and flies home.
5. **Task completed:** after its last waypoint (or, in a formation sweep, when it has no rows left) the drone reports the task as `COMPLETED` and flies home. A monitoring drone holds its station until Mission Control releases it, then reports `COMPLETED` and flies home.
6. **Returned:** the drone switches to `CHARGING` and notifies Mission Control, which requests that the base store it.

Storing a drone in the middle of a task aborts the task and reports it as `FAILED`.

Battery is consumed in proportion to the 3D distance flown. A monitoring drone also uses `charge_use_rate_per_second_idling` while it hovers on its station or waits above it.

### Navigation and Obstacle Avoidance

- **Sensing.** Four horizontal disc-type proximity sensors (front, back, left, right, each a 90° fan), one downward sensor (`prox_below`, about 1 m reach) and one upward sensor (`prox_up`, about 0.6 m reach) are read at 10 Hz. A model without `prox_up` still works; the drone then never sees anything above it.
  - Hits on the drone itself, the ground and roads are ignored.
  - Each hit is stored with the surface normal of what was hit.
  - Points are remembered for 0.5 s, so a sensor that flickers at the edge of its range doesn't make the avoidance jitter. A new hit replaces any remembered point within 0.1 m of it, so a wall seen repeatedly isn't counted several times.
  - Buildings within `DETECTION_RANGE` are reported as possible POIs.
  - The downward sensor is not used for avoidance. It reports ground obstacles the drone flies over as obstacle detections, and roofs below (during a hop or while crossing above them) as possible POIs. When descending, it keeps the drone from landing on something (see below).
  - The upward sensor only reports another drone above.
- **Vertical guards.** These hold for every drone, whatever its task, and only stop vertical movement:
  - A drone never climbs while something is above it. A climb is paused until the space above is clear.
  - In normal navigation, a drone does not descend while something closer than `below_clearance` below it reaches above the altitude it is descending to. It keeps moving horizontally, so it slides out from over the other drone and then descends. The base pad sits below the drone's home altitude, so it never blocks a landing.
  - A hop's climb that stays blocked for `climb_wait_timeout`, for example under a monitor holding its station, moves `leave_offset` aside along the street and climbs there. If that is blocked too, the drone tries the other directions.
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

The same navigation is used for exploration and returning to base. Monitors fly a planned route above the roofs instead (see [Monitoring](#monitoring)). All of these parameters are set in `config/nav_controller_config.yaml`.

**Altitude layers.** The roofs are at 2.0 m.

| Layer | Altitude | Used by |
|---|---|---|
| Sweep layer | `cruise_altitude` (1.3 m) | Formation sweeps and single waypoints (option 5), below the roofs so the side sensors see the buildings, and low enough for the downward sensor to see ground obstacles |
| Station layer | `station_altitude` (2.0 m) | Monitors on their station: over an intersection, at roof height |
| Travel layer | `escape_altitude` (2.5 m) | Hops, and monitors travelling to and from their station |

Sweep drones therefore pass under monitors without seeing them as obstacles. The travel layer is 0.5 m above the stations: high enough that Mission Control sees a waiting replacement as above the station and that the two drones stay apart, and close enough that the replacement sees the monitor with its downward sensor. Keep that gap between 0.5 and 1.0 m when changing the altitudes.

A sweep drone that hops onto an intersection where a monitor hovers sees it with the downward sensor and hops on to the next intersection, or accepts its target from above.

### Formation Sweep

A formation sweep is decentralized. Mission Control sends every member the same task: the area, the list of members and the altitude. From then on the drones coordinate among themselves, with no leader:

- **Rows.** The rows are the intersection rows inside the area. With `n` members, the formation sweeps `n` rows at a time (a *strip*), one drone per street, side by side. Members are ranked by ID (`drone_2` before `drone_10`), and the member of rank `s` takes the `s`-th row of the strip. The drone visits every intersection of its row and sees the buildings on both sides.
- **Snake order.** Strips alternate direction: the first runs from the lowest to the highest x, the next back, and so on. Between strips all members move up the same edge street together, so they never cross. If the last strip has fewer rows than members, the rows go to the highest ranks. The others finish and fly home without crossing the formation.
- **State sharing.** Each member publishes its state (strip, last intersection reached, distance along the row, active members) on `formation.state.<drone>` at 5 Hz, and reads everyone else's.
- **Keeping formation.** A member moves on to the next intersection only once every other active member has reached the previous one. Otherwise it waits at its intersection, at `cruise_altitude`. While flying along the row, a member that is ahead of the slowest one slows down, to as little as `min_speed_scale` of its speed. Obstacle avoidance and hops work as usual; hops are never slowed.
- **Assembly.** The first intersection of the first strip has no wait, so drones that are deployed early fly to their start and wait there until everyone has arrived. Because Mission Control deploys the farthest start first, every waiting drone is farther from the deployment point than the ones still to come, and a drone whose start is the deployment point itself is deployed last.
- **Next strip.** A member starts the next strip only once every active member has finished the current one and reports the same set of active members. Each member then works out the next strip from that set, so all of them arrive at the same split.
- **Dropouts.** A member that leaves (low battery, stored) publishes `LEFT`. A member not heard from for `peer_timeout` is dropped, as is one never heard from within `assembly_timeout` (for example, a failed deployment). Every state message carries the sender's list of active members, so a member dropped by one drone is dropped by all. A drone that finds itself dropped reports `FAILED` and flies home. The others stop waiting for a dropped member at once and split the remaining rows among themselves from the next strip on. Only the rest of the dropped member's current row is missed. The charge check before the mission makes dropouts unlikely.
- **Finishing.** Each member reports `COMPLETED` when it has no rows left and flies home. Mission Control then stores it as usual.

### Monitoring

A monitoring task keeps drones hovering over an area for as long as it runs. Mission Control does all the staffing; the user only sets the area and the number of drones.

- **Stations.** The area is split into as many regions as drones (a grid close to square), and each region's station is its intersection nearest to the region's centre.
- **Getting there.** A monitor climbs in place to `escape_altitude`, crosses straight to its station, and descends vertically to `station_altitude`. If something is below it (the drone it replaces, or a drone passing), it waits above until the space has been clear for `descend_clear_time`. After `station_wait_timeout` it moves `leave_offset` aside above the roofs, pauses and comes back, so a drone below that has to climb out can do so.
- **Holding.** On its station the drone hovers and uses `charge_use_rate_per_second_idling`. Its task stays `MONITORING`.
- **Relief.** Mission Control compares each monitor's hover time left (its charge above what it needs to fly home) with how long a replacement takes from the deployment point. When the time left is at most `relief_factor` × that + `relief_margin`, it deploys the eligible drone with the most charge to the same station. The replacement waits above the station. Once Mission Control sees it there, it releases the old drone, which reports `COMPLETED` and leaves. The replacement descends once the old drone is well away, so the station is empty for only a few seconds.
- **Leaving.** A released drone first moves `leave_offset` along the street at the station altitude, out from under its replacement, then climbs to `escape_altitude`, crosses above the roofs and lands at the base, where it is stored. A climb blocked for `climb_wait_timeout` moves on along the street and tries again. A drone whose battery runs low leaves the same way, reporting `FAILED`.
- **No drone available.** If no drone has the charge for a station that needs one, Mission Control prints one notice for that station. The old drone stays until its battery sends it home. Once a drone is sent to the station again, Mission Control prints a second notice.
- **Changing the number of drones.** The stations are recomputed for the same area. With fewer stations, the drones with the least charge fly home first. The remaining drones are matched to the new stations, closest first, and those that need to move fly there above the roofs. New stations get drones from the available ones.
- **Ending.** Every drone of the task flies home, and drones still waiting for deployment are taken out of the queue.

## Ground Robots

Ground robots clear the POIs the drones find. They have the same states and the same lifecycle as the drones (stored, deployed, task, home, charging, stored), and their own deployment point and deployment queue.

### Investigation

1. A deployed robot gets the building and all obstacles known so far. It picks the closest side of the building it can reach and that no other robot has taken.
2. It drives to the middle of that street, turns to the wall and goes inside: the model disappears from the simulation, so the street is free for others.
3. Inside, it reports its work time, in simulation time, twice per second. A building is cleared once the work of all robots that were inside adds up to its clear time (`clear_time_range` in `building_config.yaml`). Two robots inside therefore need half the time. Each starts when it arrives.
4. The robots report the civilians found, appear again where they disappeared once the street is free, and drive straight to their next building, or home.

**Dividing the load.** Every chosen building gets one robot first. Robots left over join the building with the longest estimated finish time (drive there + clear time). With more buildings than robots, the remaining buildings wait, and a robot that is done gets the one it can reach soonest, if it has the charge for it.

**Charge.** A robot is sent to a building only if its charge covers the route there and home (× `route_margin`), clearing the building alone, and the reserve. One that runs low anyway reports `FAILED` and drives home. Its work counts, and Mission Control sends another robot once one is eligible. If there is none, it logs one notice and the building waits. A building no robot can reach, or where robots fail three times in a row, is skipped with a notice.

### Driving

- **Routes.** A\* along the roads, from intersection to intersection, around all known obstacles. The route is planned again at every intersection. The robot turns on the spot at an intersection and drives along the centre of the street.
- **Obstacles.** Ground obstacles block a street completely. A robot reports the ones it sees with its front sensor. If it sees a new one, it returns to the last intersection if it has already left it, and plans again. Mission Control passes every newly detected obstacle on to all ground robots.
- **Right of way.** A street fits one robot, so each street and intersection is used by one robot at a time. Robots publish what they hold, what they want and the route they still have ahead, and settle it among themselves: a robot enters only what no other holds, and the lower number goes first if two ask at once. If two meet head-on, the one with the higher number drives aside to an intersection the other doesn't need and waits until it has passed. A robot that waits longer than `claim_timeout` for any other reason plans around the occupied street.
- **Jams.** A robot that has waited three times `claim_timeout` for a street, or hasn't come closer to its goal for 90 s, goes first until it gets there. The others clear its route: each drives to the nearest free intersection off it, and if robots are in the way, those move up one place. This happens, for example, when a robot leaves the base while others are queuing to come home.
- **Stuck.** A robot that is commanded to move but doesn't for `stuck_time` reverses and tries again. After three tries it reports `FAILED` and tries to get home.

The robots move by their wheels in the physics simulation. They drive on the generated ground, the only solid part of the map: roads, buildings and obstacles are seen by sensors but don't stop a robot. Their pose is read back every step, so wheel slip is corrected along the way.

### The Ground Robot Model

`coppelia/model/ground_robot.ttm` needs:

- Four wheel joints in velocity mode: `front_left_wheel`, `front_right_wheel`, `back_right_wheel` and `back_left_wheel`, each with the wheel's shape below it. The joints may point either way along the axle: the script measures which direction drives forward.
- A proximity sensor `prox_front` at the front, centred and level, 0.2–0.3 m above the road, with a narrow volume (about 20°) and a range of about 0.8 m.
- The script stub at a place where `../front_left_wheel` finds the joint.
- An upright model frame. The heading, turning centre, track, wheel radius and wheel directions are measured from the wheels at start.
- At most 0.45 m from the turning centre to its farthest corner. That is the free space at an intersection; the script prints a warning if the model is larger.

The base needs a dummy `GroundDeploymentPoint` next to `DeploymentPoint`, over a road intersection at least one block from the drones' one, with its x axis along a road. The base scales the robots to `GROUND_ROBOT_SCALE` (75 %, top of `coppelia/base.py`) when it loads them, including the range of `prox_front`; the model file keeps its size. The limits above apply to the scaled robot.

The deployment point can be above the road (0.5 m, for example): the robot drops onto the road and starts driving once it has settled. Only its x and y count for the way home.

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
| `<drone>.formation.request` | Mission Control → drone | `FormationSweepTaskMessage` (answered on `<drone>.explore.response`) |
| `formation.state.<drone>` | drone → other drones | `FormationStateMessage` |
| `<drone>.monitor.request` / `.response` | Mission Control ↔ drone | `MonitoringTaskMessage` / `MonitoringResponseMessage`. A request with the drone's current task ID moves it to a new station |
| `<drone>.monitor.release` | Mission Control → drone | `MonitoringReleaseMessage` (answered `COMPLETED` on `<drone>.monitor.response`) |
| `<drone>.poi` | drone → Mission Control | `POIMessage` |
| `<drone>.obstacle` | drone → Mission Control | `ObstacleMessage` |
| `<drone>.return.completed` | drone → Mission Control | `RobotReturnCompletedMessage` |
| `<ground robot>.reset_pose`, `.activate`, `.deactivate`, `.status`, `.obstacle`, `.return.completed` | as for drones | as for drones |
| `<ground robot>.investigate.request` / `.response` | Mission Control ↔ ground robot | `InvestigationTaskMessage` / `InvestigationResponseMessage` |
| `<ground robot>.investigate.progress` | ground robot → Mission Control | `InvestigationProgressMessage` |
| `<ground robot>.investigate.finish` | Mission Control → ground robot | `InvestigationFinishMessage`, with the next building if there is one. Repeated until the robot answers `COMPLETED` |
| `<ground robot>.civilians` | ground robot → Mission Control | `CivilianMessage` |
| `ground.obstacles` | Mission Control → ground robots | `KnownObstaclesMessage` |
| `map.cleared` | Mission Control → map script | `ClearedBuildingsMessage`: all cleared buildings, sent on every change and repeated every 2 s |
| `ground.state.<ground robot>` | ground robot → other ground robots | `GroundRobotStateMessage` |

Robots send their status at about 5 Hz while deployed and 1 Hz while stored, and also immediately when activated or deactivated. The status includes the drone's base location, which Mission Control uses for the charge estimate. Each detected building is reported once per drone. Mission Control then checks whether the building is actually a POI. Ground obstacles are reported once per sighting: a robot reports the same obstacle again only after it has been out of view for `sighting_gap`.

### Obstacle Position Estimates

Robots report where they measured an obstacle and how precise the measurement is (its variance). The measurement is simulated: the obstacle's true centre plus a random error in x and y. Drones measure with a standard deviation of 0.15 m, ground robots with 0.05 m (`obstacle_sensing_config.yaml`).

Mission Control combines all reports of an obstacle into one estimate, weighting each report by 1 / variance (a Kalman filter for something that doesn't move). With the default values, one ground robot report counts as much as nine drone reports. Every report lowers the variance of the estimate. Menu option 3 shows:

```
Obstacle ID: obstacle_4 | Estimate: (3.04, 6.01) | Variance: 0.0020 m² (± 0.09 m per axis, 95 %)
    Reports: 3 (2 drone, 1 ground robot) | Error to true position: 0.04 m | Last detected by robot id: ground_robot_2
```

The true x is within the ± of the estimated x with a probability of 95 %, and so is the true y. The error is the actual distance to the obstacle on the map, which a real Mission Control would not know.

The estimates are for information only. Routes are planned with the obstacles' IDs and map positions, so an imprecise estimate never opens or blocks a street.

### Map IDs

Buildings and ground obstacles are identified by their map IDs (`building_<n>`, `obstacle_<n>`), which are also their object names in the scene. Mission Control generates the same map from the same configuration and looks the IDs up there. Ground robots plan their routes around the detected obstacles with the A* `PathPlanner`, which treats an obstacle within 0.3 m of a road segment as blocking it.

Robot publishers never use the blocking subscription handshake, so a missing subscriber cannot stall the simulation.

## Configuration

All configuration files are in `config/`. Values not set in a file fall back to the defaults of the corresponding dataclass. Files are looked up in `./config/` first, then in the repository's `config/`.

| File | Used by | Main settings |
|---|---|---|
| `map_config.yaml` | `Map` (CoppeliaSim and Mission Control) | `seed`, grid `rows`/`cols`/`spacing`, building and obstacle probabilities, visual dimensions |
| `building_config.yaml` | `Building` | Probability that a building is a POI, civilian count range, clear time range, collapse probability |
| `drone_config.yaml` | `Drone` | `max_speed`, battery consumption per meter and per second hovering (`charge_use_rate_per_second_idling`), `battery_reserve`, `return_safety_factor`, `battery_charge_rate` |
| `ground_robot_config.yaml` | `GroundRobot`, Mission Control | `max_speed`, `max_turn_rate`, `turn_gain` (makes up for wheel slip when turning), battery, `route_margin` of the estimates, `claim_timeout`, `stuck_time`, `pad_clearance` |
| `nav_controller_config.yaml` | `NavigationController`, Mission Control | Speed limits, controller gains, goal tolerances, obstacle influence distance and repulsion gain, hop over obstacles (altitude, stuck detection, timeout), altitude layers (`cruise_altitude`, `station_altitude`, `escape_altitude`), vertical guards (`below_clearance`, `climb_wait_timeout`) |
| `obstacle_sensing_config.yaml` | `Drone` and `GroundRobot` scripts | Precision of obstacle measurements (`drone_position_std`, `ground_robot_position_std`), `sighting_gap` between reports of the same obstacle |
| `monitoring_config.yaml` | `Drone`, Mission Control | `min_monitor_time` (eligibility), relief timing (`relief_factor`, `relief_margin`, `deploy_overhead`), `leave_offset`, `station_wait_timeout`, `descend_clear_time` |
| `formation_config.yaml` | `FormationSweep`, Mission Control | `peer_timeout`, `assembly_timeout`, `state_period`, speed matching (`speed_gain`, `min_speed_scale`), deployment of every mission (`pad_clearance`, `pad_clear_timeout`), `energy_margin` of the charge estimates |

Changing `map_config.yaml` changes the map in both CoppeliaSim and Mission Control. Restart both after editing it.

Constants specific to the simulation, such as the number of robots (`NUM_DRONES` and `NUM_GROUND_ROBOTS` in `coppelia/base.py`) and the sensing and status rates (top of `coppelia/drone.py` and `coppelia/ground_robot.py`), are defined at the top of the scripts.

## Development

```bash
uv add <package>   # add a dependency
uv build           # build the package
```

Project files:

- `pyproject.toml`: package metadata, dependencies, entry points (`broker`, `mission_control`, `mission_control_logs`) and build configuration.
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
- Ground robots follow the road network only. One that is blocked on every side waits and tries again; it has no equivalent of the drone's hop.
- A ground robot that stops for good in a street (for example a crashed script) keeps that street occupied for the others.
- One street to the base carries about six ground robots. With more, they still get through, but spend much of their time making room for each other.
- A ground robot that was deployed by hand and has no task occupies the deployment point: no other ground robot is deployed until it gets a task or is stored.
- If the robot that finishes a building's work leaves it in the same moment because of low battery, the building is cleared but its civilians are not reported.
- The error of obstacle measurements is simulated, and independent for every sighting. Real sensors also have errors that repeat, which more reports don't average out.
- Obstacle estimates are kept in memory only, like everything Mission Control knows: they start again when it is restarted.
- Drones don't use the A* `PathPlanner`; they fly straight to their waypoints.
- In a formation sweep, the rest of a dropped member's current row is not swept. A member that is dropped by the others while the strip is changing can, rarely, end up with a different split from the rest.
- A formation sweep flies along the rows, so vertical road segments are only flown over on the edge streets, and ground obstacles on the other vertical segments are not detected.
- The flight home after a sweep is a straight line to the base through the buildings, so it is where most hops happen. Drones heading home at the same time can pass close to each other, especially while hopping.
- Messaging uses plain PUB/SUB with no delivery acknowledgment. A message sent before its subscriber is connected is lost.
- Mission Control follows monitors through their status messages. If a release is lost, the old drone stays on its station under its replacement, which moves aside every `station_wait_timeout` and comes back.
- Monitoring stations come from splitting the area into a grid of regions, so some numbers of drones (for example 3, on a 2 × 2 grid) leave part of the area without a station.
- Monitors crossing above the roofs at the same time rely on the side sensors to keep apart, like hopping drones.
- The vertical guards need the upward sensor (`prox_up`) in the drone model, and the downward sensor reaching about 1 m. With a shorter downward sensor, a sweep drone at 1.3 m does not see ground obstacles, so they are not reported.
