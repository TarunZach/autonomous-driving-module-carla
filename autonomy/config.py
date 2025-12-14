from dataclasses import dataclass


@dataclass
class Config:
    host: str = "host.docker.internal"
    port: int = 2000
    target_speed_kmh: float = 30.0
    aeb_ttc_threshold_s: float = 2.0
    tick_hz: int = 20
    enable_weather: bool = True
    enable_jaywalker: bool = True
    enable_black_ice: bool = True
