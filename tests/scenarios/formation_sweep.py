"""Formation sweeps with several drones in the kinematic harness.

Run:  uv run python tests/scenarios/formation_sweep.py
Exits with status 1 if any check fails.

Steps N real Drones together over generated 4x4 maps. The drones start from
one home point (the pad) and are deployed like Mission Control does it:
farthest start first, at least 5 s apart, and only once every drone already
deployed has left the pad.
Each sees the others as point obstacles. Their formation state messages pass
through serialize/deserialize, as over the broker.

Checks, for every map and N = 1, 2, 3:
- every intersection of the area is visited;
- no drone enters a building; all complete and get home;
- once assembled, members in a strip stay within about one block of each
  other along the row;
- each drone uses no more charge than Mission Control's estimate allows;
- drones never come closer than MIN_SEPARATION to each other, in particular
  no drone is deployed into one waiting at its start (pad on a row start and
  pad beside the map);
- members waiting at a gate sit at cruise_altitude (the drone deployed
  last used to reach its first waypoint still climbing and wait up to
  altitude_tolerance lower);
- no climbs while sweeping. Climbs on the diagonal flight home (the existing
  return-to-base behaviour) are printed but allowed.
Also a dropout (one drone forced home on low battery mid-sweep: every row
except the rest of its row is still swept) and a silent member (the others
stop waiting for it after peer_timeout). Climbs are printed.

The sweep flies at cruise_altitude (the sweep layer). A last case puts
monitors hovering at station_altitude on intersections of the swept rows,
with the upward and downward sensors modelled: every intersection is still
visited, without climbs while sweeping, and no drone comes within
MIN_SEPARATION of a monitor.
"""

import math
import uuid

from dcs_world.communication.messages import (
    FormationMemberState,
    FormationStateMessage,
    FormationSweepTaskMessage,
)
from dcs_world.communication.serializer import deserialize, serialize
from dcs_world.geometry import Pose
from dcs_world.robot.drone import Drone
from dcs_world.robot.navigation.navigation_controller import (
    NavigationControllerConfig,
)
from dcs_world.config.config_loader import ConfigLoader
from dcs_world.robot.formation import (
    FormationConfig,
    area_columns,
    deployment_order,
    area_rows,
    required_soc,
)
from dcs_world.robot.utils.robot_status import RobotStatus
from dcs_world.world import Map, MapConfig

from checks import check, finish
from sim_harness import (
    DETECTION_PERIOD,
    FLIGHT_ALTITUDE,
    MERGE_DISTANCE,
    OBSTACLE_MEMORY,
    inside_building,
    map_boxes,
    sense,
    sense_vertical,
    silence_drone_logs,
)

NAV = ConfigLoader.load("nav_controller_config.yaml", NavigationControllerConfig)
SWEEP_ALTITUDE = NAV.cruise_altitude      # sweep layer
STATION_ALTITUDE = NAV.station_altitude   # monitors

HOME = (-1.0, 0.0)      # deployment point, on the street west of (0, 0)
PAD_ON_ROW = (0.0, 0.0)  # deployment point on the first row's start
STAGGER = 5.0           # s between deployments, as in Mission Control
MIN_SEPARATION = 0.3    # m between any two flying drones
HOLD_SETTLE = 2.0       # s a member waits at a gate before its altitude is checked
HOLD_ALTITUDE_ERROR = 0.02  # m from cruise_altitude allowed while waiting
DT = 0.05
VISIT_RADIUS = 0.25     # m: an intersection this close counts as visited


class Run:
    """Result of one formation flight."""

    def __init__(self):
        self.time = 0.0
        self.climbs = 0
        self.sweep_climbs = 0   # climbs while sweeping (not on the way home)
        self.hit = False
        self.visited: set[tuple[float, float]] = set()
        self.max_spread = 0.0
        self.hold_altitude_error = 0.0  # worst |z - cruise| after HOLD_SETTLE
        self.used: dict[str, float] = {}       # charge used until home
        self.returned: set[str] = set()
        self.rows_of: dict[str, set[float]] = {}
        self.responses: dict[str, list[str]] = {}


def fly_formation(
    world_map,
    n,
    area=None,
    drop=None,          # (drone_id, time): forced home on low battery
    silence=None,       # (drone_id, time): stops running and publishing
    t_max=3000.0,
    home_xy=HOME,
    monitors=(),        # (x, y): drones hovering at STATION_ALTITUDE
):
    config = world_map.config
    boxes = map_boxes(world_map)
    area = area or (0.0, config.cols * config.spacing, 0.0, config.rows * config.spacing)

    home = Pose.from_coordinates(*home_xy, FLIGHT_ALTITUDE, 0.0)
    ids = [f"drone_{i + 1}" for i in range(n)]
    drones = {
        drone_id: Drone(id=drone_id, init_pose=home, base_location=home)
        for drone_id in ids
    }
    task = FormationSweepTaskMessage(
        task_id=uuid.uuid4().hex, members=ids, area=list(area),
        altitude=SWEEP_ALTITUDE,
    )
    static = [(x, y, STATION_ALTITUDE) for x, y in monitors]

    run = Run()
    run.min_monitor_distance = float("inf")
    deployed: list[str] = []
    order = deployment_order(area, ids, home_xy, config)
    last_deploy = -STAGGER
    run.min_separation = float("inf")
    memory = {drone_id: [] for drone_id in ids}
    next_detection = 0.0
    previous_phase = {drone_id: None for drone_id in ids}
    silent: set[str] = set()
    held = {drone_id: 0.0 for drone_id in ids}  # s waiting at a gate
    t = 0.0

    def flying(drone_id):
        return drone_id in deployed and drone_id not in silent

    while t < t_max:
        # Staggered deployment, then the task, as Mission Control does.
        pad_clear = all(
            math.hypot(drones[d].pose.x - home_xy[0], drones[d].pose.y - home_xy[1])
            >= formation_config.pad_clearance
            for d in deployed
        )
        waiting = [d for d in order if d not in deployed]
        if waiting and t - last_deploy >= STAGGER and (
            pad_clear or t - last_deploy >= formation_config.pad_clear_timeout
        ):
            drone_id = waiting[0]
            last_deploy = t
            drone = drones[drone_id]
            drone.activate()
            response = drone.assign_formation_sweep(task)
            assert response.status.name == "ACCEPTED", response
            deployed.append(drone_id)

        if drop and drop[0] in deployed and t >= drop[1] and drop[0] not in run.used:
            drone = drones[drop[0]]
            if drone.formation is not None:
                drone.soc = drone.required_return_battery - 0.5

        if silence and t >= silence[1]:
            silent.add(silence[0])

        # Sensing at 10 Hz, as coppelia/drone.py does.
        if t >= next_detection:
            for drone_id in filter(flying, ids):
                drone = drones[drone_id]
                blockers = [
                    (other.pose.x, other.pose.y, other.pose.z)
                    for other_id, other in drones.items()
                    if other_id != drone_id and other_id in deployed
                    and other_id not in run.returned
                ] + static
                kept = [(ts, o) for ts, o in memory[drone_id] if t - ts <= OBSTACLE_MEMORY]
                for o in sense(drone, boxes, blockers):
                    kept = [
                        (ts, m) for ts, m in kept
                        if (m.position - o.position).magnitude > MERGE_DISTANCE
                    ] + [(t, o)]
                memory[drone_id] = kept
                if static:
                    drone.above_distance, drone.below_distance = sense_vertical(
                        drone, blockers)
            next_detection += DETECTION_PERIOD

        for drone_id in filter(flying, ids):
            drone = drones[drone_id]
            before_xy = (drone.pose.x, drone.pose.y)
            drone.run(DT, [o for _, o in memory[drone_id]])

            pose = drone.pose

            # Waiting at a gate: a sweeping member that did not move
            # horizontally. After HOLD_SETTLE it must sit at cruise_altitude.
            if (
                drone.formation is not None
                and drone.formation.state == FormationMemberState.ACTIVE
                and drone._escape_phase is None
                and (pose.x, pose.y) == before_xy
            ):
                held[drone_id] += DT
                if held[drone_id] >= HOLD_SETTLE:
                    run.hold_altitude_error = max(
                        run.hold_altitude_error, abs(pose.z - SWEEP_ALTITUDE))
            else:
                held[drone_id] = 0.0
            run.hit |= inside_building(pose, boxes)

            if drone._escape_phase == "climb" and previous_phase[drone_id] is None:
                run.climbs += 1
                run.sweep_climbs += drone.formation is not None
            previous_phase[drone_id] = drone._escape_phase

            for ix in area_columns(area, config):
                for iy in area_rows(area, config):
                    if math.hypot(pose.x - ix, pose.y - iy) < VISIT_RADIUS:
                        run.visited.add((ix, iy))

            if drone.formation is not None and drone.formation.row_y is not None:
                run.rows_of.setdefault(drone_id, set()).add(drone.formation.row_y)

            while (response := drone.consume_exploration_response()) is not None:
                run.responses.setdefault(drone_id, []).append(response.status.name)

            if drone.return_completed and drone_id not in run.returned:
                run.returned.add(drone_id)
                run.used[drone_id] = 100.0 - drone.soc

        # Message bus: state messages through the serializer to every peer.
        for drone_id in filter(flying, ids):
            while (msg := drones[drone_id].consume_formation_state()) is not None:
                payload = serialize(msg)
                for other_id in filter(flying, ids):
                    if other_id != drone_id:
                        drones[other_id].on_formation_state(
                            deserialize(payload, FormationStateMessage)
                        )

        # Spread along the row of members flying the same strip.
        sweeping = [
            drones[d].formation for d in filter(flying, ids)
            if drones[d].formation is not None
            and drones[d].formation.state == FormationMemberState.ACTIVE
            and drones[d]._escape_phase is None
        ]
        for strip in {f.strip for f in sweeping}:
            same = [f for f in sweeping if f.strip == strip and f.reached >= 0]
            if len(same) >= 2 and len(same) == len([f for f in sweeping if f.strip == strip]):
                progress = [f.progress(drones[f.own_id].pose) for f in same]
                run.max_spread = max(run.max_spread, max(progress) - min(progress))

        flying_now = [
            drones[d].pose for d in filter(flying, ids) if d not in run.returned
        ]
        for pose in flying_now:
            for m in static:
                run.min_monitor_distance = min(
                    run.min_monitor_distance, math.dist((pose.x, pose.y, pose.z), m))
        for i, a in enumerate(flying_now):
            for b in flying_now[i + 1:]:
                run.min_separation = min(
                    run.min_separation,
                    math.dist((a.x, a.y, a.z), (b.x, b.y, b.z)),
                )

        t += DT

        if all(d in run.returned or d in silent for d in ids) and len(deployed) == n:
            break

    run.time = t
    run.drones = drones
    run.area = area
    return run


def expected_intersections(area, config):
    return {(x, y) for x in area_columns(area, config) for y in area_rows(area, config)}


silence_drone_logs()

formation_config = FormationConfig()
drone_config = Drone(id="probe").config

for seed in (1, 2, 3, 42):
    world_map = Map(MapConfig(seed=seed, rows=4, cols=4))
    world_map.generate_map(seed=seed)
    config = world_map.config

    for n in (1, 2, 3):
        run = fly_formation(world_map, n)
        label = f"seed {seed} N={n}"
        expected = expected_intersections(run.area, config)

        estimate = required_soc(
            HOME, HOME, run.area, n, config, SWEEP_ALTITUDE,
            drone_config.charge_use_rate_per_meter,
            formation_config.energy_margin,
            drone_config.battery_reserve,
        )
        worst_used = max(run.used.values(), default=float("inf"))

        print(f"--- {label}: t={run.time:.0f}s climbs={run.climbs} "
              f"(sweeping {run.sweep_climbs}) "
              f"spread={run.max_spread:.2f}m used={worst_used:.1f}% "
              f"estimate={estimate:.1f}%")

        check(f"{label}: every intersection visited", run.visited >= expected,
              f"missed {sorted(expected - run.visited)}" if not run.visited >= expected else "")
        check(f"{label}: no building hit", not run.hit)
        check(f"{label}: drones keep apart (>= {MIN_SEPARATION} m)",
              run.min_separation >= MIN_SEPARATION, f"{run.min_separation:.2f} m")
        check(f"{label}: no climbs while sweeping", run.sweep_climbs == 0,
              run.sweep_climbs)
        check(f"{label}: all drones home", len(run.returned) == n,
              f"{len(run.returned)}/{n}")
        check(f"{label}: all completed (not failed)",
              all(run.responses.get(d) == ["COMPLETED"] for d in run.drones))
        check(f"{label}: members stay level (spread <= spacing + 0.5)",
              run.max_spread <= config.spacing + 0.5, f"{run.max_spread:.2f} m")
        check(f"{label}: members wait at cruise altitude",
              run.hold_altitude_error <= HOLD_ALTITUDE_ERROR,
              f"{run.hold_altitude_error:.3f} m")
        check(f"{label}: charge used within estimate",
              worst_used <= estimate - drone_config.battery_reserve,
              f"{worst_used:.1f}% <= {estimate - drone_config.battery_reserve:.1f}%")

# ------------------------------------------------------------------
# Deployment point on the first row's start: the drone starting there is
# deployed last, so nobody is spawned into a drone waiting at its start.
# ------------------------------------------------------------------

world_map = Map(MapConfig(seed=42, rows=4, cols=4))
world_map.generate_map(seed=42)

for n in (2, 3):
    run = fly_formation(world_map, n, home_xy=PAD_ON_ROW)
    expected = expected_intersections(run.area, world_map.config)
    label = f"pad on row start N={n}"
    print(f"--- {label}: t={run.time:.0f}s climbs={run.climbs} "
          f"(sweeping {run.sweep_climbs}) min separation={run.min_separation:.2f}m")
    check(f"{label}: drone starting at the pad is deployed last",
          deployment_order(run.area, list(run.drones), PAD_ON_ROW, world_map.config)[-1]
          == "drone_1")
    check(f"{label}: drones keep apart (>= {MIN_SEPARATION} m)",
          run.min_separation >= MIN_SEPARATION, f"{run.min_separation:.2f} m")
    check(f"{label}: every intersection visited, all home, no hit",
          run.visited >= expected and len(run.returned) == n and not run.hit)
    check(f"{label}: no climbs while sweeping", run.sweep_climbs == 0, run.sweep_climbs)
    check(f"{label}: members wait at cruise altitude",
          run.hold_altitude_error <= HOLD_ALTITUDE_ERROR,
          f"{run.hold_altitude_error:.3f} m")

# ------------------------------------------------------------------
# Dropout: drone_2 goes home on low battery during the first strip.
# The others recompute the split, so every other row is still swept.
# ------------------------------------------------------------------

world_map = Map(MapConfig(seed=42, rows=4, cols=4))
world_map.generate_map(seed=42)
config = world_map.config

run = fly_formation(world_map, 3, drop=("drone_2", 40.0))
dropped = run.drones["drone_2"]
dropped_rows = run.rows_of.get("drone_2", set())
expected = {p for p in expected_intersections(run.area, config) if p[1] not in dropped_rows}

print(f"--- dropout: t={run.time:.0f}s climbs={run.climbs} rows of drone_2={sorted(dropped_rows)}")
check("dropout: dropped drone reports FAILED and flies home",
      "FAILED" in run.responses["drone_2"] and "drone_2" in run.returned,
      run.responses["drone_2"])
check("dropout: dropped drone swept only one row", len(dropped_rows) == 1, sorted(dropped_rows))
check("dropout: all other rows swept", run.visited >= expected,
      f"missed {sorted(expected - run.visited)}" if not run.visited >= expected else "")
check("dropout: the others complete and get home",
      all(run.drones[d].task_status.name == "COMPLETED" for d in ("drone_1", "drone_3"))
      and {"drone_1", "drone_3"} <= run.returned)
check("dropout: no building hit", not run.hit)

# ------------------------------------------------------------------
# Silent member: drone_3 stops publishing (and hovers) mid-sweep.
# ------------------------------------------------------------------

run = fly_formation(world_map, 3, silence=("drone_3", 40.0))
others = ("drone_1", "drone_2")

print(f"--- silent member: t={run.time:.0f}s climbs={run.climbs}")
check("silent member: the others complete and get home",
      all(run.drones[d].task_status.name == "COMPLETED" for d in others)
      and set(others) <= run.returned)
check("silent member: the others dropped it",
      all("drone_3" not in (run.drones[d].formation.active if run.drones[d].formation else set())
          for d in others))
check("silent member: no building hit", not run.hit)

# Status of the silent drone is untouched: it is still executing.
check("silent member: the silent drone itself was not stepped",
      run.drones["drone_3"].status == RobotStatus.EXECUTING)

# ------------------------------------------------------------------
# Monitors hovering on swept intersections (station layer, below the
# sweep layer): the sweep passes over them.
# ------------------------------------------------------------------

for seed in (1, 42):
    world_map = Map(MapConfig(seed=seed, rows=4, cols=4))
    world_map.generate_map(seed=seed)
    config = world_map.config
    monitors = [(2.0, 2.0), (6.0, 4.0), (4.0, 8.0)]

    run = fly_formation(world_map, 2, monitors=monitors)
    expected = expected_intersections(run.area, config)
    label = f"monitors below, seed {seed}"
    print(f"--- {label}: t={run.time:.0f}s climbs={run.climbs} "
          f"(sweeping {run.sweep_climbs}) "
          f"closest to a monitor={run.min_monitor_distance:.2f}m")
    check(f"{label}: every intersection visited", run.visited >= expected,
          f"missed {sorted(expected - run.visited)}" if not run.visited >= expected else "")
    check(f"{label}: no climbs while sweeping", run.sweep_climbs == 0, run.sweep_climbs)
    check(f"{label}: never near a monitor (>= {MIN_SEPARATION} m)",
          run.min_monitor_distance >= MIN_SEPARATION, f"{run.min_monitor_distance:.2f} m")
    check(f"{label}: all complete and get home, no hit",
          len(run.returned) == 2 and not run.hit
          and all(run.responses.get(d) == ["COMPLETED"] for d in run.drones))

finish()
