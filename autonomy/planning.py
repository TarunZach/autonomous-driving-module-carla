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
    Stable short experiment:
    - Lane keeping via Pure Pursuit + smoothing + rate limiting
    - Speed PI control with traction-aware targets
    - Black ice zone activated after stable cruising speed
    - Slip mitigation reduces throttle only (no forced braking)
    - No-stall guard prevents full stop on ice
    - Metrics are recorded externally via Metrics class
    """

    def __init__(
        self,
        world: carla.World,
        ego: carla.Vehicle,
        cfg: Config,
        ice_zone,
        metrics,
    ):
        self.world = world
        self.ego = ego
        self.cfg = cfg
        self.ice_zone = ice_zone
        self.metrics = metrics

        # Speed controller
        self.speed_pid = PID(
            cfg.speed_kp, cfg.speed_ki, cfg.speed_kd, integral_limit=30.0
        )

        # Save original physics (for ice restore)
        self._orig_physics = ego.get_physics_control()
        self._ice_physics_applied = False

        # State
        self._last_traction = None
        self._last_slip_log_t = -999.0
        self._t0 = time.time()

        # Steering memory (rate limiting / smoothing)
        self._steer_prev = 0.0

    def close(self):
        """Nothing to clean up here (metrics handled externally)."""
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
        Pure Pursuit lane keeping with smoothing and rate limiting.
        """
        m = self.world.get_map()
        ego_tf = self.ego.get_transform()
        ego_loc = ego_tf.location

        wp = m.get_waypoint(
            ego_loc,
            project_to_road=True,
            lane_type=carla.LaneType.Driving,
        )
        if wp is None:
            return 0.0

        nxt = wp.next(self.cfg.lookahead_m)
        target_wp = nxt[0] if nxt else wp
        target_loc = target_wp.transform.location

        forward = ego_tf.get_forward_vector()
        right = ego_tf.get_right_vector()
        rel = target_loc - ego_loc

        x = rel.x * forward.x + rel.y * forward.y + rel.z * forward.z
        y = rel.x * right.x + rel.y * right.y + rel.z * right.z

        if x < 0.1:
            desired = 0.0
        else:
            alpha = math.atan2(y, x)
            Ld = max(2.0, math.sqrt(x * x + y * y))
            desired = math.atan2(2.0 * self.cfg.wheelbase_m * math.sin(alpha), Ld)

        desired = clamp(desired * 1.4, -self.cfg.steer_limit, self.cfg.steer_limit)

        max_delta = self.cfg.steer_rate_limit_per_s * dt
        desired = clamp(
            desired,
            self._steer_prev - max_delta,
            self._steer_prev + max_delta,
        )

        steer = (
            self.cfg.steer_lowpass_alpha * self._steer_prev
            + (1.0 - self.cfg.steer_lowpass_alpha) * desired
        )

        self._steer_prev = steer
        return clamp(steer, -self.cfg.steer_limit, self.cfg.steer_limit)

    def step(self, t: float, dt: float) -> carla.VehicleControl:
        loc = self.ego.get_transform().location

        # --- Ice activation gating ---
        current_speed = speed_kmh(self.ego)
        self.ice_zone.update_activation(
            speed_kmh=current_speed,
            threshold_kmh=self.cfg.ice_activation_speed_kmh,
            hold_s=self.cfg.ice_activation_hold_s,
            sim_time=t,
        )

        in_ice = self.cfg.enable_black_ice and self.ice_zone.contains(self.world, loc)

        wet = self.cfg.enable_weather and is_wet_weather(
            self.world,
            self.cfg.wet_precipitation_threshold,
            self.cfg.wet_wetness_threshold,
        )

        # --- Physics handling ---
        if in_ice and not self._ice_physics_applied:
            apply_ice_physics_once(self.ego, self.cfg.ice_friction_factor)
            self._ice_physics_applied = True

        if not in_ice and self._ice_physics_applied:
            self.ego.apply_physics_control(self._orig_physics)
            self._ice_physics_applied = False

        # --- Traction state ---
        state = self._traction_state(in_ice, wet)
        if state != self._last_traction:
            print(f"[TRACTION] {state} at t={t:.2f}s")
            self._last_traction = state

        # --- Target speed & throttle caps ---
        target_speed, throttle_cap = self._targets_for_state(state)
        if state == "ICE":
            target_speed = max(target_speed, self.cfg.ice_min_speed_kmh)

        # --- Steering ---
        steer = self._pure_pursuit_steer(dt)

        # Curve-aware speed reduction
        curve_scale = max(self.cfg.curve_speed_scale_min, 1.0 - abs(steer))
        target_speed *= curve_scale

        # --- Speed control ---
        v = speed_kmh(self.ego)
        accel_cmd = self.speed_pid.step(target_speed - v, dt)

        throttle = clamp(accel_cmd, 0.0, throttle_cap)
        brake = clamp(-accel_cmd, 0.0, self.cfg.max_brake)

        # --- Slip mitigation (throttle only) ---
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
                    f"[SLIP] t={t:.2f}s | "
                    f"yaw={yaw_rate_abs(self.ego):.2f} | "
                    f"lat={lateral_speed_abs(self.ego):.2f}"
                )
                self._last_slip_log_t = now

        # --- No-stall guard (AFTER slip mitigation) ---
        if state == "ICE" and v < self.cfg.ice_min_speed_kmh:
            throttle = max(throttle, self.cfg.ice_min_throttle)
            brake = 0.0

        control = carla.VehicleControl(
            throttle=throttle,
            brake=brake,
            steer=steer,
        )

        self.ego.apply_control(control)
        return control, state
