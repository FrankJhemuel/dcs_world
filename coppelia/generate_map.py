import random

from dcs_world.communication import Subscriber
from dcs_world.communication.messages import ClearedBuildingsMessage
from dcs_world.world import Map, MapConfig


# * ============================================================
# * CONFIGURATION
# * ============================================================

SEED = None

ROWS = None
COLS = None
SPACING = None

BUILDING_PROBABILITY =None
OBSTACLE_PROBABILITY = None

ROAD_WIDTH = None
ROAD_HEIGHT = None

BUILDING_MIN_SIZE = None
BUILDING_MAX_SIZE = None
BUILDING_HEIGHT = None

OBSTACLE_SIZE = None

GROUND_HEIGHT = None

ROAD_CLEARANCE = None

BUILDING_OPACITY = None

BUILDING_COLOR = [0.65, 0.65, 0.70]
POI_COLOR = [0.0, 1.0, 0.0]         # not cleared yet
CLEARED_COLOR = [0.0, 0.3, 1.0]

CLEARED_BUILDINGS_TOPIC = "map.cleared"


# * ============================================================
# * GLOBAL VARIABLES
# * ============================================================

# Keep track of objects created by this script.
generated_objects = []

# Parent object for the generated map hierarchy.
map_handle = None

# CoppeliaSim API module.
sim = None

# Dedicated random generator for visualization.
visual_rng = None

# Building ID -> (shape handle, color while not cleared).
building_shapes = {}

# IDs of the buildings shown as cleared.
shown_cleared = set()

cleared_subscriber = None



# * ============================================================
# * COPPELIASIM OBJECT CREATION
# * ============================================================


def create_map_parent():
    """Create the root object for the generated map hierarchy."""

    global map_handle

    map_handle = sim.createDummy(0.01)
    sim.setObjectAlias(map_handle, "GeneratedMap")
    sim.setObjectPosition(map_handle, -1, [0, 0, 0])

    return map_handle


def create_box(name, position, size, color):
    """Create a cuboid in the CoppeliaSim scene."""

    handle = sim.createPrimitiveShape(
        sim.primitiveshape_cuboid,
        size,
        0
    )

    sim.setObjectAlias(handle, name, 1)
    sim.setObjectPosition(handle, -1, position)

    sim.setShapeColor(
        handle,
        "",
        sim.colorcomponent_ambient_diffuse,
        color
    )

    # Add object to the map hierarchy.
    # Keep the original world position.
    sim.setObjectParent(handle, map_handle, True)

    generated_objects.append(handle)

    return handle


def clear_generated_objects():
    """Remove the previously generated map: every shape and its parent."""

    global generated_objects, map_handle, building_shapes, shown_cleared

    # sim.removeObjects only removes the objects it is given, not their
    # children, so the shapes are listed explicitly.
    handles = list(generated_objects)
    if map_handle is not None:
        handles.append(map_handle)

    if handles:
        try:
            sim.removeObjects(handles)
        except Exception as error:
            print(f"[Map] Failed to remove the generated map: {error}")

    generated_objects = []
    map_handle = None
    building_shapes = {}
    shown_cleared = set()


# * ============================================================
# * ROAD VISUALIZATION
# * ============================================================

def create_road(start, end):
    """Create a rectangular road segment between two intersections."""

    dx = end[0] - start[0]
    dy = end[1] - start[1]

    length = (dx**2 + dy**2) ** 0.5

    if length == 0:
        return

    center_x = (start[0] + end[0]) / 2
    center_y = (start[1] + end[1]) / 2

    if abs(dx) >= abs(dy):
        size = [length, ROAD_WIDTH, ROAD_HEIGHT]
    else:
        size = [ROAD_WIDTH, length, ROAD_HEIGHT]

    # The ground is centered at z = 0.
    # Place the road directly on its upper surface, with a tiny clearance.
    ground_top = GROUND_HEIGHT / 2
    road_z = ground_top + ROAD_HEIGHT / 2 + ROAD_CLEARANCE

    create_box(
        "GeneratedMap_Road",
        [center_x, center_y, road_z],
        size,
        [0.15, 0.15, 0.15]
    )


def visualize_roads(world_map):
    """Visualize the road network using row-major intersection order."""

    intersections = world_map.road_network.get_intersections()

    expected_count = (ROWS + 1) * (COLS + 1)

    if len(intersections) != expected_count:
        raise ValueError(
            f"Expected {expected_count} intersections, "
            f"got {len(intersections)}."
        )

    points = [
        [position.x, position.y]
        for position in intersections
    ]

    grid = [
        points[row * (COLS + 1):(row + 1) * (COLS + 1)]
        for row in range(ROWS + 1)
    ]

    # Horizontal connections.
    for row in range(ROWS + 1):
        for col in range(COLS):
            create_road(
                grid[row][col],
                grid[row][col + 1]
            )

    # Vertical connections.
    for row in range(ROWS):
        for col in range(COLS + 1):
            create_road(
                grid[row][col],
                grid[row + 1][col]
            )


# * ============================================================
# * BUILDING VISUALIZATION
# * ============================================================

def visualize_buildings(world_map):
    """Visualize buildings using their generated center positions."""
    
    for index, building in enumerate(world_map.buildings):

        position = building.position
        id = building.id

        width = visual_rng.uniform(BUILDING_MIN_SIZE, BUILDING_MAX_SIZE)
        depth = visual_rng.uniform(BUILDING_MIN_SIZE, BUILDING_MAX_SIZE)

        color = POI_COLOR if building.poi_status.is_poi else BUILDING_COLOR

        handle = create_box(
            id,
            [
                position.x,
                position.y,
                BUILDING_HEIGHT / 2
            ],
            [
                width,
                depth,
                BUILDING_HEIGHT
            ],
            color
        )
        building_shapes[id] = (handle, color)

        if BUILDING_OPACITY < 1.0:
            sim.setShapeColor(
                handle,
                "",
                sim.colorcomponent_transparency,
                [BUILDING_OPACITY]
            )


def on_cleared_buildings(msg: ClearedBuildingsMessage):
    """Show the buildings Mission Control lists as cleared in blue.

    The message has all of them and is repeated, so only changes are drawn.
    A building no longer listed (Mission Control was restarted) gets its
    first color back.
    """

    global shown_cleared

    cleared = building_shapes.keys() & set(msg.buildings)

    for id in cleared ^ shown_cleared:
        handle, color = building_shapes[id]

        sim.setShapeColor(
            handle,
            "",
            sim.colorcomponent_ambient_diffuse,
            CLEARED_COLOR if id in cleared else color
        )

    shown_cleared = cleared

# * ============================================================
# * OBSTACLE VISUALIZATION
# * ============================================================


def visualize_obstacles(world_map):
    """Visualize obstacles standing above the road surface."""

    for obstacle in world_map.obstacles:
        create_box(
            obstacle.id,
            [
                obstacle.position.x,
                obstacle.position.y,
                GROUND_HEIGHT / 2
                + ROAD_HEIGHT
                + ROAD_CLEARANCE
                + OBSTACLE_SIZE / 2
            ],
            [
                OBSTACLE_SIZE,
                OBSTACLE_SIZE,
                OBSTACLE_SIZE
            ],
            [0.9, 0.15, 0.1]
        )

# * ============================================================
# * MAP VISUALIZATION
# * ============================================================


def visualize_map(world_map):
    """Create the complete map visualization."""    
    clear_generated_objects()

    # Create the root of the generated map hierarchy.
    create_map_parent()

    width = COLS * SPACING
    height = ROWS * SPACING

    # Ground centered at z = 0.
    ground = create_box(
        "GeneratedMap_Ground",
        [
            width / 2,
            height / 2,
            0.0
        ],
        [
            width + SPACING,
            height + SPACING,
            GROUND_HEIGHT
        ],
        [0.35, 0.35, 0.35]
    )

    # Shapes are not solid by default: the ground robots would fall through.
    # Only the ground is made solid. The edges of solid roads (1 cm high)
    # would tilt the robots.
    sim.setObjectInt32Param(ground, sim.shapeintparam_respondable, 1)

    visualize_roads(world_map)
    visualize_buildings(world_map)
    visualize_obstacles(world_map)

    print("Map visualization complete.")
    print(f"Buildings: {len(world_map.buildings)}")
    print(f"Obstacles: {len(world_map.obstacles)}")
    print(f"Scene objects created: {len(generated_objects)}")
    
# * ============================================================
# * COPPELIASIM CALLBACKS
# * ============================================================


def sysCall_init():
    """Generate and visualize the map when simulation starts."""

    global sim, visual_rng, cleared_subscriber
    
    global SEED, ROWS, COLS, SPACING
    global BUILDING_PROBABILITY, OBSTACLE_PROBABILITY
    global ROAD_WIDTH, ROAD_HEIGHT
    global BUILDING_MIN_SIZE, BUILDING_MAX_SIZE, BUILDING_HEIGHT
    global OBSTACLE_SIZE
    global GROUND_HEIGHT, ROAD_CLEARANCE, BUILDING_OPACITY

    sim = require("sim")
    
    world_map = Map()
    
    SEED = world_map.config.seed
    ROWS = world_map.config.rows
    COLS = world_map.config.cols
    SPACING = world_map.config.spacing
    BUILDING_PROBABILITY = world_map.config.building_probability
    OBSTACLE_PROBABILITY = world_map.config.obstacle_probability
    ROAD_WIDTH = world_map.config.road_width
    ROAD_HEIGHT = world_map.config.road_height
    BUILDING_MIN_SIZE = world_map.config.building_min_size
    BUILDING_MAX_SIZE = world_map.config.building_max_size
    BUILDING_HEIGHT = world_map.config.building_height
    OBSTACLE_SIZE = world_map.config.obstacle_size
    GROUND_HEIGHT = world_map.config.ground_height
    ROAD_CLEARANCE = world_map.config.road_clearance
    BUILDING_OPACITY = world_map.config.building_opacity
    
    visual_rng = random.Random(SEED)
    
    world_map.generate_map()

    visualize_map(world_map)

    cleared_subscriber = Subscriber(
        topic=CLEARED_BUILDINGS_TOPIC,
        message_type=ClearedBuildingsMessage,
        callback=on_cleared_buildings
    )


def sysCall_actuation():

    cleared_subscriber.receive()


def sysCall_cleanup():
    """Clean up generated objects when the script stops."""

    global cleared_subscriber

    if cleared_subscriber is not None:
        cleared_subscriber.close()
        cleared_subscriber = None

    clear_generated_objects()
