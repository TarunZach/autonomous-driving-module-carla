import time
import carla

from config import Config
from world import load_world, set_adverse_weather, spawn_ego_on_lane, follow_camera
from scenarios import BlackIceZone
from planning import AutonomyExperiment
from metrics import Metrics


def main():
    cfg = Config()

    client = carla.Client(cfg.host, cfg.port)
    client.set_timeout(cfg.timeout_s)

    world = load_world(client, cfg.map_name)
    set_adverse_weather(world, cfg.enable_weather)

    ego = spawn_ego_on_lane(world)

    ice_zone = BlackIceZone(
        world=world,
        ego=ego,
        start_ahead_m=cfg.ice_start_ahead_m,
        length_m=cfg.ice_length_m,
    )

    metrics = Metrics(world, ego, cfg)
    exp = AutonomyExperiment(world, ego, cfg, ice_zone, metrics)

    dt = 1.0 / cfg.tick_hz
    steps = int(cfg.duration_s * cfg.tick_hz)

    print("=== Lane Keep + Traction Experiment (short) ===")
    print(f"Map: {cfg.map_name} | duration: {cfg.duration_s}s | tick_hz: {cfg.tick_hz}")
    print("Ice zone is lane-aligned and starts a few meters ahead of the ego.")

    try:
        for i in range(steps):
            t = i * dt
            control, traction_state = exp.step(t, dt)

            metrics.record(
                t=t,
                steer=control.steer,
                throttle=control.throttle,
                brake=control.brake,
                traction_state=traction_state,
            )

            if cfg.follow_camera:
                follow_camera(world, ego, cfg.camera_distance_m, cfg.camera_height_m)

            time.sleep(dt)

    finally:
        metrics.finalize()
        exp.close()
        ego.destroy()
        print(f"Done. Metrics CSV written to: {cfg.log_csv}")


if __name__ == "__main__":
    main()
