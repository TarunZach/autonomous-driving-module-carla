import random
import carla


def load_world(client: carla.Client, map_name: str) -> carla.World:
    return client.load_world(map_name)


def set_adverse_weather(world: carla.World, enable: bool):
    if not enable:
        return
    w = world.get_weather()
    # Strong rain + wet road + mild fog (tunable)
    w.precipitation = 70.0
    w.wetness = 80.0
    w.fog_density = 5.0
    world.set_weather(w)


def spawn_ego_on_lane(world: carla.World) -> carla.Vehicle:
    """
    Robust spawn:
    - uses map spawn points
    - ensures waypoint is Driving lane and not a junction
    - retries using try_spawn_actor
    """
    bp = world.get_blueprint_library().filter("vehicle.tesla.model3")[0]
    m = world.get_map()
    sps = m.get_spawn_points()
    if not sps:
        raise RuntimeError("No spawn points available")

    # Shuffle for variety but keep stability
    random.shuffle(sps)

    for sp in sps:
        wp = m.get_waypoint(
            sp.location, project_to_road=True, lane_type=carla.LaneType.Driving
        )
        if wp is None or wp.is_junction:
            continue
        ego = world.try_spawn_actor(bp, sp)
        if ego is not None:
            return ego

    # Fallback: try any spawn point
    for sp in sps:
        ego = world.try_spawn_actor(bp, sp)
        if ego is not None:
            return ego

    raise RuntimeError("Failed to spawn ego after multiple attempts")


def follow_camera(world: carla.World, ego: carla.Vehicle, dist: float, height: float):
    spectator = world.get_spectator()
    tf = ego.get_transform()
    back = tf.get_forward_vector() * (-dist)
    cam_tf = carla.Transform(tf.location + back + carla.Location(z=height), tf.rotation)
    spectator.set_transform(cam_tf)
