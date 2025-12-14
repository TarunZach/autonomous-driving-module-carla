import carla
from scenarios import BlackIceZone


def cruise_control(current_kmh, target_kmh):
    err = target_kmh - current_kmh
    throttle = max(0.0, min(0.6, 0.03 * err))
    brake = 0.0 if err > -5 else min(0.4, -0.02 * err)
    return throttle, brake


def stability_adjust(vehicle, throttle, steer):
    if BlackIceZone.contains(vehicle.get_transform().location):
        return throttle * 0.5, steer * 0.7
    return throttle, steer
