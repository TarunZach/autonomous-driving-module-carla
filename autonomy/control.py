import carla


class PID:
    def __init__(self, kp: float, ki: float, kd: float, integral_limit: float = 10.0):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.integral_limit = float(integral_limit)
        self.i = 0.0
        self.prev = None

    def reset(self):
        self.i = 0.0
        self.prev = None

    def step(self, e: float, dt: float) -> float:
        self.i += e * dt
        if self.i > self.integral_limit:
            self.i = self.integral_limit
        if self.i < -self.integral_limit:
            self.i = -self.integral_limit

        d = 0.0 if self.prev is None else (e - self.prev) / max(dt, 1e-6)
        self.prev = e
        return self.kp * e + self.ki * self.i + self.kd * d


def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


def normalize_angle_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def apply_ice_physics_once(vehicle: carla.Vehicle, factor: float):
    """
    Multiply tire friction by factor (once on entry).
    Physics is restored using a saved original physics control on exit.
    """
    phys = vehicle.get_physics_control()
    for w in phys.wheels:
        w.tire_friction = max(0.1, w.tire_friction * factor)
    vehicle.apply_physics_control(phys)
