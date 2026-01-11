import math
import carla


def speed_kmh(vehicle: carla.Vehicle) -> float:
    v = vehicle.get_velocity()
    return 3.6 * math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)


def yaw_rate_abs(vehicle: carla.Vehicle) -> float:
    # CARLA angular velocity is in rad/s
    return abs(vehicle.get_angular_velocity().z)


def lateral_speed_abs(vehicle: carla.Vehicle) -> float:
    v = vehicle.get_velocity()
    right = vehicle.get_transform().get_right_vector()
    return abs(v.x * right.x + v.y * right.y + v.z * right.z)


def is_wet_weather(
    world: carla.World, precip_thresh: float, wetness_thresh: float
) -> bool:
    w = world.get_weather()
    return (w.precipitation >= precip_thresh) or (w.wetness >= wetness_thresh)


def slip_detected(
    vehicle: carla.Vehicle,
    throttle: float,
    min_speed_kmh: float,
    throttle_thresh: float,
    yaw_rate_thresh: float,
    lateral_speed_thresh: float,
) -> bool:
    # Gate by speed to avoid noise-triggered slip at standstill/creep
    if speed_kmh(vehicle) < min_speed_kmh:
        return False
    if throttle < throttle_thresh:
        return False
    return (yaw_rate_abs(vehicle) > yaw_rate_thresh) or (
        lateral_speed_abs(vehicle) > lateral_speed_thresh
    )
