from dataclasses import dataclass


@dataclass
class Config:
    # Connection
    host: str = "host.docker.internal"
    port: int = 2000
    timeout_s: float = 30.0

    # Map
    map_name: str = "Town04"

    # Short demo
    tick_hz: int = 20
    duration_s: float = 20.0

    # Weather
    enable_weather: bool = False
    wet_precipitation_threshold: float = 80.0
    wet_wetness_threshold: float = 80.0

    # Target speeds (keep reasonable so it moves visibly)
    target_speed_kmh_dry: float = 28.0
    target_speed_kmh_wet: float = 22.0
    target_speed_kmh_ice: float = 14.0
    ice_min_speed_kmh: float = 10.0  # prevents full stop on ice
    ice_min_throttle: float = 0.18

    # Throttle caps
    max_throttle_dry: float = 0.65
    max_throttle_wet: float = 0.45
    max_throttle_ice: float = 0.30

    # Normal braking cap (not for AEB)
    max_brake: float = 0.55

    # Speed PI(D)
    speed_kp: float = 0.08
    speed_ki: float = 0.01
    speed_kd: float = 0.0

    # Lane keeping: Pure Pursuit
    lookahead_m: float = 12.0  # 10-16 typically stable
    wheelbase_m: float = 2.8  # approx passenger car

    # Steering smoothing (prevents left-right jitter)
    steer_limit: float = 0.55  # absolute steer clamp
    steer_rate_limit_per_s: float = 1.2  # max change per second
    steer_lowpass_alpha: float = 0.65  # 0..1 (higher = smoother)

    # Curve speed adaptation
    curve_speed_scale_min: float = 0.55

    # Slip detection (gate by speed so we don't trigger while barely moving)
    slip_min_speed_kmh: float = 12.0
    slip_throttle_threshold: float = 0.30
    slip_yaw_rate_threshold: float = 1.0  # rad/s (raised a lot)
    slip_lateral_speed_threshold: float = 1.5
    slip_throttle_backoff_factor: float = 0.70
    slip_log_cooldown_s: float = 0.8

    # Black ice zone (lane aligned)
    enable_black_ice: bool = True
    ice_start_ahead_m: float = 6.0
    ice_length_m: float = 14.0
    ice_friction_factor: float = 0.40
    ice_activation_speed_kmh: float = 18.0  # must reach this speed first
    ice_activation_hold_s: float = 1.0

    # Logging
    log_csv: str = "traction_lane_experiment.csv"

    # Camera follow
    follow_camera: bool = True
    camera_distance_m: float = 7.0
    camera_height_m: float = 3.0
