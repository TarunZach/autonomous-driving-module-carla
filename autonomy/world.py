import random
import carla


def spawn_ego(world: carla.World):
    bp = world.get_blueprint_library().filter("vehicle.tesla.model3")[0]
    spawn = random.choice(world.get_map().get_spawn_points())
    return world.spawn_actor(bp, spawn)
