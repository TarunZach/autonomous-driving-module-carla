import math


def speed_mps(vehicle):
    v = vehicle.get_velocity()
    return math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)


def ttc_to_actor(ego, other):
    rel = other.get_transform().location - ego.get_transform().location
    speed = max(speed_mps(ego), 0.1)
    dist = math.sqrt(rel.x**2 + rel.y**2 + rel.z**2)
    return dist / speed
