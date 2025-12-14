import time
import carla
from config import Config
from world import spawn_ego
from planning import step
from scenarios import JaywalkerScenario


def main():
    cfg = Config()
    client = carla.Client(cfg.host, cfg.port)
    client.set_timeout(30.0)

    world = client.get_world()
    ego = spawn_ego(world)

    scenario = JaywalkerScenario(world)
    if cfg.enable_jaywalker:
        scenario.spawn()

    spectator = world.get_spectator()

    try:
        for _ in range(600):
            tf = ego.get_transform()
            spectator.set_transform(
                carla.Transform(
                    tf.location + tf.get_forward_vector() * -6 + carla.Location(z=3),
                    tf.rotation,
                )
            )

            step(world, ego, cfg)
            time.sleep(1.0 / cfg.tick_hz)

    finally:
        scenario.cleanup()
        ego.destroy()


if __name__ == "__main__":
    main()
