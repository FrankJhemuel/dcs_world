DRONE_ID_SIGNAL = "dcs_world.drone_id_counter"
GROUND_ROBOT_ID_SIGNAL = "dcs_world.ground_robot_id_counter"

def get_next_drone_id(sim) -> str:
    """Generate a unique drone ID using a CoppeliaSim integer signal."""

    counter = sim.getInt32Signal(DRONE_ID_SIGNAL)

    if counter is None:
        counter = 0

    counter += 1
    sim.setInt32Signal(DRONE_ID_SIGNAL, counter)

    return f"drone_{counter}"

def get_next_ground_robot_id(sim) -> str:
    """Generate a unique ground robot ID using a CoppeliaSim integer signal."""

    counter = sim.getInt32Signal(GROUND_ROBOT_ID_SIGNAL)

    if counter is None:
        counter = 0

    counter += 1
    sim.setInt32Signal(GROUND_ROBOT_ID_SIGNAL, counter)

    return f"ground_robot_{counter}"


def set_detectable(sim, model_handle: int, enabled: bool) -> None:
    """Enable or disable proximity sensor detectability of a model."""

    shapes = sim.getObjectsInTree(model_handle, sim.object_shape_type, 0)

    for shape in shapes:
        properties = sim.getObjectSpecialProperty(shape)

        if enabled:
            properties |= sim.objectspecialproperty_detectable
        else:
            properties &= ~sim.objectspecialproperty_detectable

        sim.setObjectSpecialProperty(shape, properties)


def set_model_present(sim, model_handle: int, present: bool) -> None:
    """Show a model, or take it out of the world: invisible, not simulated,
    and not seen by sensors. Its scripts keep running."""

    inactive = (
        sim.modelproperty_not_visible
        | sim.modelproperty_not_dynamic
        | sim.modelproperty_not_respondable
    )
    properties = sim.getModelProperty(model_handle)

    sim.setModelProperty(
        model_handle,
        properties & ~inactive if present else properties | inactive,
    )
    set_detectable(sim, model_handle, present)
