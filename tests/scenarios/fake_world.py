"""A fake CoppeliaSim with several scripts (helper, not run directly).

FakeWorld is the `sim` module for coppelia/base.py and for one
coppelia/ground_robot.py per ground robot. It keeps the objects' poses,
drives the models from their wheel speeds, and computes the front sensor
against the generated map and the other robots. Bus replaces the broker, so
the real Mission Control application can run in the same process.

The ground robot model is awkward on purpose: its origin is at the rear and
its +y axis points forward. Its right wheel joints are mirrored (`mirrored`), as in
the real model: a positive speed turns them backward.
"""

import fnmatch
import math
import runpy
import types
from pathlib import Path

import dcs_world.communication as communication
from dcs_world.communication.serializer import deserialize, serialize

from ground_harness import LENGTH, SENSOR_RANGE, WIDTH, box, overlap, ray

COPPELIA = Path(__file__).resolve().parents[2] / "coppelia"
WHEEL_RADIUS = 0.08
HALF_BASE = 0.2         # front and back wheels from the turning centre
HALF_TRACK = 0.16
OFFSET = 0.2            # model origin behind the turning centre
ROAD_Z = 0.111
SENSOR_Z = 0.25


class Bus:
    """In-process publish/subscribe with the real serializer."""

    def __init__(self):
        self.subscribers = []
        self.log = []   # (topic, message)
        bus = self

        class Publisher:
            def __init__(self, topic, handshake=False, **_):
                self.topic, self.handshake, self.closed = topic, handshake, False

            def publish(self, message):
                assert not self.closed
                bus.log.append((self.topic, message))
                data = serialize(message)
                for subscriber in bus.subscribers:
                    if fnmatch.fnmatchcase(self.topic, subscriber.topic):
                        subscriber.queue.append(data)

            def close(self):
                self.closed = True

        class Subscriber:
            def __init__(self, topic, message_type, callback=None):
                self.topic, self.message_type = topic, message_type
                self.callback, self.queue, self.closed = callback, [], False
                bus.subscribers.append(self)

            def receive(self):
                queue, self.queue = self.queue, []
                for data in queue:
                    self.callback(deserialize(data, self.message_type))

            def close(self):
                self.closed = True
                if self in bus.subscribers:
                    bus.subscribers.remove(self)

        self.Publisher, self.Subscriber = Publisher, Subscriber

    def install(self, *modules):
        for module in (communication, *modules):
            module.Publisher, module.Subscriber = self.Publisher, self.Subscriber


class FakeWorld:
    handle_all = -2
    object_shape_type = 100
    stringparam_scene_path = 101
    modelproperty_not_visible = 1
    modelproperty_not_dynamic = 2
    modelproperty_not_respondable = 4
    objectspecialproperty_detectable = 8

    def __init__(self, world_map, pad=(0.0, 0.0, 0.5), ground_point=True, prox=True, slip=0.42, mirrored=True):
        self.t, self.dt = 0.0, 0.05
        self.slip, self.prox, self.mirrored = slip, prox, mirrored
        self.signals = {}
        self.objects = {}
        self.models = {}        # ground robot model handle -> its parts
        self.next = 1
        self.contacts = []
        self.scaled = []        # (model, factor); the fake keeps its size
        self.wheel_calls = 0
        size = world_map.config.obstacle_size
        self.static = [(self.make(b.id), box(b.position.x, b.position.y, 1, 1)) for b in world_map.buildings]
        self.static += [(self.make(o.id), box(o.position.x, o.position.y, size, size)) for o in world_map.obstacles]
        self.base = self.make("Base")
        self.make("DeploymentPoint", self.base, (10.0, 10.0, 1.0))
        if ground_point:
            self.make("GroundDeploymentPoint", self.base, pad)

    def make(self, alias, parent=-1, position=(0.0, 0.0, 0.0), kind="other"):
        handle, self.next = self.next, self.next + 1
        self.objects[handle] = types.SimpleNamespace(
            alias=alias, parent=parent, position=list(position), yaw=0.0, kind=kind,
            properties=0, special=8, speed=0.0)
        return handle

    # --- what base.py uses ---
    def getStringParam(self, _):
        return str(COPPELIA / "scene")

    def loadModel(self, path):
        root = self.make(Path(path).stem, kind="shape")
        if "ground" in path:
            wheels = {}
            for name, along, left in (("front_left_wheel", 1, 1), ("front_right_wheel", 1, -1),
                                      ("back_right_wheel", -1, -1), ("back_left_wheel", -1, 1)):
                # forward is +y, so left is -x
                wheels[name] = self.make(name, root, (-left * HALF_TRACK, OFFSET + along * HALF_BASE, 0.0), "joint")
                self.make("wheel_shape", wheels[name], kind="wheel")
            sensor = self.make("prox_front", root) if self.prox else -1
            self.models[root] = types.SimpleNamespace(wheels=wheels, sensor=sensor)
        return root

    def scaleObjects(self, handles, factor, positions_too):
        self.scaled.append((self.objects[handles[0]].alias, factor))

    def removeModel(self, handle, delayed=False):
        for child in self.getObjectsInTree(handle):
            self.objects.pop(child, None)
        self.models.pop(handle, None)

    def isHandle(self, handle):
        return handle in self.objects

    def setObjectAlias(self, handle, alias):
        self.objects[handle].alias = alias

    def setObjectPosition(self, handle, relative, position):
        self.objects[handle].position = list(position)

    def setObjectOrientation(self, handle, relative, orientation):
        self.objects[handle].yaw = orientation[2]

    def getObjectOrientation(self, handle, relative):
        return [0.0, 0.0, self.objects[handle].yaw]

    def getModelProperty(self, handle):
        return self.objects[handle].properties

    def setModelProperty(self, handle, value):
        self.objects[handle].properties = value

    def getObjectSpecialProperty(self, handle):
        return self.objects[handle].special

    def setObjectSpecialProperty(self, handle, value):
        self.objects[handle].special = value

    # --- what ground_robot.py uses as well ---
    def getObjectPosition(self, handle, relative):
        return list(self.objects[handle].position)

    def getObjectAlias(self, handle):
        return self.objects[handle].alias

    def getObjectParent(self, handle):
        return self.objects[handle].parent

    def getObjectsInTree(self, root, kind=-2, options=0):
        found = [root]
        for handle, item in self.objects.items():
            if item.parent in found:
                found.append(handle)
        if kind == self.object_shape_type:
            found = [h for h in found if self.objects[h].kind in ("shape", "wheel")]
        return found

    def getShapeBB(self, handle):
        if self.objects[handle].kind == "wheel":
            return [0.05, 2 * WHEEL_RADIUS, 2 * WHEEL_RADIUS], [0, 0, 0, 0, 0, 0, 1]
        return [WIDTH, LENGTH, 0.4], [0, OFFSET, 0, 0, 0, 0, 1]

    def poseToMatrix(self, pose):
        return [1, 0, 0, pose[0], 0, 1, 0, pose[1], 0, 0, 1, pose[2]]

    def getObjectMatrix(self, handle, relative):
        if relative == handle:
            return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0]
        if self.objects[handle].kind == "wheel":   # relative to the model
            x, y, z = self.objects[self.objects[handle].parent].position
            return [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z]
        if self.objects[handle].kind == "joint":   # relative to the model
            x, y, z = self.objects[handle].position
            axis = -self.wheel_sign(handle)        # left is -x
            return [0, 0, axis, x, 0, -axis, 0, y, 1, 0, 0, z]
        item = self.objects[handle]
        c, s = math.cos(item.yaw), math.sin(item.yaw)
        x, y, z = item.position
        return [c, -s, 0, x, s, c, 0, y, 0, 0, 1, z]

    def wheel_sign(self, joint):
        return -1 if self.mirrored and "right" in self.objects[joint].alias else 1

    def multiplyVector(self, m, v):
        return [sum(m[4 * r + k] * v[k] for k in range(3)) + m[4 * r + 3] for r in range(3)]

    def setJointTargetVelocity(self, handle, speed):
        self.wheel_calls += 1
        self.objects[handle].speed = speed

    def getExplicitHandling(self, handle):
        return 0

    def getSimulationTimeStep(self):
        return self.dt

    def getSimulationTime(self):
        return self.t

    def getInt32Signal(self, name):
        return self.signals.get(name)

    def setInt32Signal(self, name, value):
        self.signals[name] = value

    # --- the world ---
    def centre(self, root):
        """Turning centre and heading (the model's +y axis)."""
        item = self.objects[root]
        heading = item.yaw + math.pi / 2
        return (item.position[0] + OFFSET * math.cos(heading),
                item.position[1] + OFFSET * math.sin(heading), heading)

    def present(self, root):
        item = self.objects[root]
        return item.properties & 7 == 0 and item.special & 8

    def footprint(self, root):
        x, y, heading = self.centre(root)
        return box(x, y, LENGTH, WIDTH, heading)

    def readProximitySensor(self, sensor):
        root = self.objects[sensor].parent
        x, y, heading = self.centre(root)
        origin = (x + math.cos(heading) * LENGTH / 2, y + math.sin(heading) * LENGTH / 2)
        self.objects[sensor].position = [*origin, SENSOR_Z]
        self.objects[sensor].yaw = heading
        # A robot is hit on one of its child shapes, not on the model itself.
        targets = self.static + [
            (self.getObjectsInTree(r, self.object_shape_type)[1], self.footprint(r))
            for r in self.models if r != root and self.present(r)]
        best = (0, 0.0, [0, 0, 0], -1, [0, 0, 1])
        for handle, poly in targets:
            if abs(poly[0][0] - x) > 2.5 or abs(poly[0][1] - y) > 2.5:
                continue
            d = ray(origin, heading, poly)
            if d is not None and d <= SENSOR_RANGE and (not best[0] or d < best[1]):
                best = (1, d, [d, 0, 0], handle, [-1, 0, 0])
        return best

    def advance(self):
        """Move the models by their wheel speeds; one simulation step."""
        self.t += self.dt
        roots = [r for r in self.models if self.present(r)]
        for root in roots:
            item, wheels = self.objects[root], self.models[root].wheels
            item.position[2] = max(ROAD_Z + WHEEL_RADIUS, item.position[2] - 1.0 * self.dt)
            left, right = (
                self.objects[joint].speed * self.wheel_sign(joint) * WHEEL_RADIUS
                for joint in (wheels["front_left_wheel"], wheels["front_right_wheel"]))
            x, y, heading = self.centre(root)
            v, w = (left + right) / 2, (right - left) / (2 * HALF_TRACK) * self.slip
            x += v * math.cos(heading) * self.dt
            y += v * math.sin(heading) * self.dt
            heading += w * self.dt
            item.yaw = heading - math.pi / 2
            item.position[0] = x - OFFSET * math.cos(heading)
            item.position[1] = y - OFFSET * math.sin(heading)
        prints = [(self.objects[r].alias, self.footprint(r)) for r in roots]
        for k, (name, poly) in enumerate(prints):
            for handle, other in self.static:
                if abs(poly[0][0] - other[0][0]) < 2 and abs(poly[0][1] - other[0][1]) < 2 and overlap(poly, other):
                    self.contacts.append((name, self.objects[handle].alias, round(self.t)))
            for name2, poly2 in prints[k + 1:]:
                if overlap(poly, poly2):
                    self.contacts.append((name, name2, round(self.t)))


class ScriptView:
    """The `sim` module as one script sees it: paths are relative to it."""

    def __init__(self, world, root):
        self._world, self._root = world, root

    def __getattr__(self, name):
        return getattr(self._world, name)

    def getObject(self, path, options=None):
        if path == "..":
            return self._root
        name = path.removeprefix("../")
        for handle in self._world.getObjectsInTree(self._root):
            if self._world.objects[handle].alias == name:
                return handle
        if options and options.get("noError"):
            return -1
        raise KeyError(path)


class FakeMapSim:
    """The `sim` module for generate_map.py: shapes with a name and a color."""

    primitiveshape_cuboid = 1
    colorcomponent_ambient_diffuse = 2
    colorcomponent_transparency = 3
    shapeintparam_respondable = 4

    def __init__(self):
        self.shapes = {}        # handle -> {"alias", "color"}
        self.next = 1
        self.color_calls = 0

    def createDummy(self, size):
        handle, self.next = self.next, self.next + 1
        self.shapes[handle] = {"alias": "", "color": None}
        return handle

    def createPrimitiveShape(self, kind, size, options):
        return self.createDummy(0)

    def setObjectAlias(self, handle, alias, options=0):
        self.shapes[handle]["alias"] = alias

    def setShapeColor(self, handle, name, component, color):
        self.color_calls += 1
        if component == self.colorcomponent_ambient_diffuse:
            self.shapes[handle]["color"] = list(color)

    def setObjectPosition(self, *args):
        pass

    setObjectParent = setObjectInt32Param = setObjectPosition

    def removeObjects(self, handles):
        for handle in handles:
            del self.shapes[handle]

    def colors(self, prefix):
        return {s["alias"]: s["color"] for s in self.shapes.values() if s["alias"].startswith(prefix)}


def load_map_script(map_sim):
    """Load coppelia/generate_map.py. Not initialized.

    As a module, unlike load_script: it keeps its state in globals, which
    runpy clears when it returns.
    """
    script = {"__name__": "generate_map", "require": lambda name: map_sim}
    source = COPPELIA / "generate_map.py"
    exec(compile(source.read_text(), str(source), "exec"), script)
    return script


def load_script(filename, world, root):
    """Load a script of coppelia/ as a child of `root`. Not initialized."""
    view = ScriptView(world, root)
    return runpy.run_path(
        str(COPPELIA / filename),
        init_globals={"require": lambda name: view, "self": types.SimpleNamespace()},
    )
