"""A minimal stand-in for CoppeliaSim's `sim` module.

Lets `coppelia/drone.py` be loaded and driven (sysCall_init, sysCall_actuation,
detect_objects, sysCall_cleanup) without CoppeliaSim. It implements only the
calls that script makes.

Scene layout used by the fake:
- handle 1: the drone model ("drone_7"), 2: its target, 3: its base,
  11-14: proximity sensors front/back/left/right (14 is explicitly handled);
  15: downward proximity sensor (prox_below), 16: upward (prox_up);
- handle 5: a shape of the drone's own body;
- handles 20-24: scene objects (ground, road, buildings, road obstacle
  "obstacle_1", named like generate_map.py names it); 25: another drone.
- every sensor sits at world position (10, 20, 1) with identity rotation.
"""

import runpy
import types
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
DRONE_SCRIPT = REPO_ROOT / "coppelia" / "drone.py"

SENSORS = {"../prox_front": 11, "../prox_back": 12, "../prox_left": 13, "../prox_right": 14,
           "../prox_below": 15, "../prox_up": 16}
ALIASES = {
    1: "drone_7",
    5: "Quadcopter_body",
    20: "GeneratedMap_Ground",
    21: "GeneratedMap_Road",
    22: "building_3",
    23: "obstacle_1",
    24: "building_9",
    25: "drone_3",
}
NO_HIT = (0, 0.0, [0, 0, 0], -1, [0, 0, 1])


class FakeSim:
    handle_all = -1

    def __init__(self):
        self.t = 0.0
        self.hits = {}             # sensor handle -> proximity sensor result
        self.handled = []          # sensors computed with handleProximitySensor
        self.handles = {1, 2, 3, 5, 11, 12, 13, 14, 15, 16}
        self.parent = {}
        self.signals = {}

    # --- objects ---
    def getObject(self, path, options=None):
        handle = {"..": 1, "../target": 2, "../base": 3}.get(path) or SENSORS.get(path)
        if handle is None:
            if options and options.get("noError"):
                return -1
            raise KeyError(path)
        return handle

    def getObjectAlias(self, handle):
        return ALIASES.get(handle, "unknown")

    def getObjectsInTree(self, base, object_type, options):
        return [1, 2, 5, 11, 12, 13, 14, 15, 16]

    def isHandle(self, handle):
        return handle in self.handles

    def removeObject(self, handle):
        self.handles.discard(handle)

    def setObjectParent(self, handle, parent, keep_in_place):
        self.parent[handle] = parent

    def getObjectPosition(self, handle, relative_to):
        return [10.0, 20.0, 1.0]

    def getObjectOrientation(self, handle, relative_to):
        return [0.0, 0.0, 0.0]

    def setObjectPosition(self, *args):
        pass

    def setObjectOrientation(self, *args):
        pass

    def getObjectMatrix(self, handle, relative_to):
        return [1, 0, 0, 10, 0, 1, 0, 20, 0, 0, 1, 1]

    def multiplyVector(self, matrix, vector):
        return [vector[0] + matrix[3], vector[1] + matrix[7], vector[2] + matrix[11]]

    # --- sensors ---
    def getExplicitHandling(self, handle):
        return 1 if handle == 14 else 0

    def readProximitySensor(self, handle):
        return self.hits.get(handle, NO_HIT)

    def handleProximitySensor(self, handle):
        self.handled.append(handle)
        return self.readProximitySensor(handle)

    # --- simulation ---
    def getSimulationTimeStep(self):
        return 0.05

    def getSimulationTime(self):
        return self.t

    def getInt32Signal(self, name):
        return self.signals.get(name)

    def setInt32Signal(self, name, value):
        self.signals[name] = value


def load_drone_script():
    """Load coppelia/drone.py against a FakeSim. Returns (module_globals, sim)."""
    sim = FakeSim()
    module = runpy.run_path(
        str(DRONE_SCRIPT),
        init_globals={"require": lambda name: sim, "self": types.SimpleNamespace()},
    )
    return module, sim


def hit(object_handle, distance, normal=(-1.0, 0.0, 0.0)):
    """A proximity sensor result: object detected `distance` m ahead."""
    return (1, distance, [distance, 0.0, 0.0], object_handle, list(normal))
