import carla
import random


class JaywalkerScenario:
    def __init__(self, world):
        self.world = world
        self.walker = None
        self.controller = None

    def spawn(self):
        bp_lib = self.world.get_blueprint_library()
        walker_bp = random.choice(bp_lib.filter("walker.pedestrian.*"))

        spawn = random.choice(self.world.get_map().get_spawn_points()).location
        spawn.z += 1.0

        self.walker = self.world.try_spawn_actor(walker_bp, carla.Transform(spawn))
        if not self.walker:
            return

        ctrl_bp = bp_lib.find("controller.ai.walker")
        self.controller = self.world.spawn_actor(
            ctrl_bp, carla.Transform(), attach_to=self.walker
        )
        self.controller.start()

        target = carla.Location(spawn.x - 10, spawn.y - 5, spawn.z)
        self.controller.go_to_location(target)
        self.controller.set_max_speed(1.5)

    def cleanup(self):
        if self.controller:
            self.controller.stop()
            self.controller.destroy()
        if self.walker:
            self.walker.destroy()


class BlackIceZone:
    X_MIN, X_MAX = -20, 20
    Y_MIN, Y_MAX = -20, 20

    @staticmethod
    def contains(loc):
        return (
            BlackIceZone.X_MIN <= loc.x <= BlackIceZone.X_MAX
            and BlackIceZone.Y_MIN <= loc.y <= BlackIceZone.Y_MAX
        )
