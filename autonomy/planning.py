import carla
from perception import speed_mps, ttc_to_actor
from control import cruise_control, stability_adjust


def step(world, ego, cfg):
    actors = world.get_actors().filter("*vehicle*") + world.get_actors().filter(
        "*walker.pedestrian*"
    )

    for a in actors:
        if a.id != ego.id:
            if ttc_to_actor(ego, a) < cfg.aeb_ttc_threshold_s:
                ego.apply_control(carla.VehicleControl(brake=1.0))
                return

    kmh = speed_mps(ego) * 3.6
    throttle, brake = cruise_control(kmh, cfg.target_speed_kmh)
    throttle, steer = stability_adjust(ego, throttle, 0.0)

    ego.apply_control(carla.VehicleControl(throttle=throttle, brake=brake, steer=steer))
