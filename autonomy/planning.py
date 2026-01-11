import csv
import math
import time
import carla

from config import Config
from control import PID, clamp, apply_ice_physics_once
from perception import (
    speed_kmh,
    yaw_rate_abs,
    lateral_speed_abs,
    is_wet_weather,
    slip_detected,
)


class AutonomyExperiment:
    """
    Stable short demo:
    - Lane keep via Pure Pursuit + steer smoothing + rate limiting
    - Speed PI control with traction-aware target speed and throttle caps
    - ICE zone lane-aligned and a few meters ahead of spawn
    - Slip mitigation backs off throttle ONLY (no forced braking)
    - Logs metrics to CSV + prints transitions
    """

    def __init__(self, world: carla.World, ego: carla.Vehicle, cfg: Config, ice_zone):
        self.world = world
        self.ego = ego
        self.cfg = cfg
        self.ice_zone = ice_zone

        self.speed_pid = PID(
            cfg.speed_kp, cfg.speed_ki, cfg.speed_kd, integral_limit=30.0
        )

        # Save original physics to restore after ice
        self._orig_physics = ego.get_physics_control()
        self._ice_physics_applied = False

        self._last_traction = None
        self._last_slip_log_t = -999.0
        self._t0 = time.time()

        # Steering state (for smoothing/rate limiting)
        self._steer_prev = 0.0

        # CSV logging
        self.csv = open(cfg.log_csv, "w", newline="")
        self.w = csv.writer(self.csv)
        self.w.writerow(
            [
                "t_s",
                "speed_kmh",
                "target_speed_kmh",
                "throttle",
                "throttle_cap",
                "brake",
                "steer",
                "yaw_rate",
                "lateral_speed",
                "traction_state",
                "in_ice_zone",
                "wet_weather",
                "slip_detected",
            ]
        )

    def close(self):
        try:
            self.csv.close()
        except Exception:
            pass

    def _traction_state(self, in_ice: bool, wet: bool) -> str:
        if in_ice:
            return "ICE"
        if wet:
            return "WET"
        return "DRY"

    def _targets_for_state(self, state: str):
        if state == "ICE":
            return self.cfg.target_speed_kmh_ice, self.cfg.max_throttle_ice
        if state == "WET":
            return self.cfg.target_speed_kmh_wet, self.cfg.max_throttle_wet
        return self.cfg.target_speed_kmh_dry, self.cfg.max_throttle_dry

    def _pure_pursuit_steer(self, dt: float) -> float:
        """
        Pure Pursuit steering:
        - pick waypoint ahead at lookahead distance
        - compute angle to target in vehicle frame
        - steer = atan2(2*L*sin(alpha), Ld)
        plus smoothing + rate limiting.
        """
        m = self.world.get_map()
        ego_tf = self.ego.get_transform()
        ego_loc = ego_tf.location

        wp = m.get_waypoint(
            ego_loc, project_to_road=True, lane_type=carla.LaneType.Driving
        )
        if wp is None:
            return 0.0

        nxt = wp.next(self.cfg.lookahead_m)
        target_wp = nxt[0] if nxt else wp
        target_loc = target_wp.transform.location

        # Transform target point to ego local frame (x forward, y right)
        forward = ego_tf.get_forward_vector()
        right = ego_tf.get_right_vector()
        rel = target_loc - ego_loc

        x = rel.x * forward.x + rel.y * forward.y + rel.z * forward.z
        y = rel.x * right.x + rel.y * right.y + rel.z * right.z

        # If target is behind for any reason, do nothing
        if x < 0.1:
            desired = 0.0
        else:
            alpha = math.atan2(y, x)
            Ld = max(2.0, math.sqrt(x * x + y * y))
            desired = math.atan2(2.0 * self.cfg.wheelbase_m * math.sin(alpha), Ld)

        # Convert to CARLA steer range approx [-1,1]
        # Pure pursuit output is radians; scale a bit for CARLA
        desired = clamp(desired * 1.4, -self.cfg.steer_limit, self.cfg.steer_limit)

        # Rate limiting
        max_delta = self.cfg.steer_rate_limit_per_s * dt
        desired = clamp(
            desired, self._steer_prev - max_delta, self._steer_prev + max_delta
        )

        # Low-pass smoothing
        alpha_lp = self.cfg.steer_lowpass_alpha
        steer = alpha_lp * self._steer_prev + (1.0 - alpha_lp) * desired

        self._steer_prev = steer
        return clamp(steer, -self.cfg.steer_limit, self.cfg.steer_limit)

    def step(self, t: float, dt: float):
        loc = self.ego.get_transform().location

        in_ice = self.cfg.enable_black_ice and self.ice_zone.contains(self.world, loc)
        wet = self.cfg.enable_weather and is_wet_weather(
            self.world,
            self.cfg.wet_precipitation_threshold,
            self.cfg.wet_wetness_threshold,
        )

        # Apply / restore ice physics
        if in_ice and not self._ice_physics_applied:
            apply_ice_physics_once(self.ego, self.cfg.ice_friction_factor)
            self._ice_physics_applied = True
        if (not in_ice) and self._ice_physics_applied:
            self.ego.apply_physics_control(self._orig_physics)
            self._ice_physics_applied = False

        state = self._traction_state(in_ice, wet)
        if state != self._last_traction:
            print(f"[TRACTION] {state} at t={t:.2f}s")
            self._last_traction = state

        target_speed, throttle_cap = self._targets_for_state(state)
        if state == "ICE":
            target_speed = max(target_speed, self.cfg.ice_min_speed_kmh)

        # Steering (stable)
        steer = self._pure_pursuit_steer(dt)

        # Slow down on curves (improves lane keeping a lot)
        curve_scale = max(self.cfg.curve_speed_scale_min, 1.0 - abs(steer))
        target_speed *= curve_scale

        # Speed PI control
        v = speed_kmh(self.ego)
        accel_cmd = self.speed_pid.step(target_speed - v, dt)

        throttle = clamp(accel_cmd, 0.0, throttle_cap)
        brake = clamp(-accel_cmd, 0.0, self.cfg.max_brake)

        # Slip mitigation: throttle backoff only (no braking)
        slip = slip_detected(
            self.ego,
            throttle=throttle,
            min_speed_kmh=self.cfg.slip_min_speed_kmh,
            throttle_thresh=self.cfg.slip_throttle_threshold,
            yaw_rate_thresh=self.cfg.slip_yaw_rate_threshold,
            lateral_speed_thresh=self.cfg.slip_lateral_speed_threshold,
        )
        if slip:
            throttle *= self.cfg.slip_throttle_backoff_factor

            now = time.time() - self._t0
            if now - self._last_slip_log_t > self.cfg.slip_log_cooldown_s:
                print(
                    f"[SLIP] t={t:.2f}s | yaw={yaw_rate_abs(self.ego):.2f} rad/s | lat={lateral_speed_abs(self.ego):.2f} m/s"
                )
                self._last_slip_log_t = now

        self.ego.apply_control(
            carla.VehicleControl(throttle=throttle, brake=brake, steer=steer)
        )

        # CSV metrics
        self.w.writerow(
            [
                f"{t:.2f}",
                f"{v:.2f}",
                f"{target_speed:.2f}",
                f"{throttle:.3f}",
                f"{throttle_cap:.3f}",
                f"{brake:.3f}",
                f"{steer:.3f}",
                f"{yaw_rate_abs(self.ego):.3f}",
                f"{lateral_speed_abs(self.ego):.3f}",
                state,
                int(in_ice),
                int(wet),
                int(slip),
            ]
        )
