import csv
import math
import carla


class Metrics:
    def __init__(self, world, ego, cfg):
        self.world = world
        self.map = world.get_map()
        self.ego = ego
        self.cfg = cfg

        self.rows = []

        self.prev_speed = None
        self.prev_acc = None
        self.prev_yaw = None
        self.prev_steer = None

    def _speed_kmh(self):
        v = self.ego.get_velocity()
        return 3.6 * math.sqrt(v.x**2 + v.y**2 + v.z**2)

    def _lateral_error(self):
        ego_tf = self.ego.get_transform()
        ego_loc = ego_tf.location

        wp = self.map.get_waypoint(
            ego_loc, project_to_road=True, lane_type=carla.LaneType.Driving
        )
        if wp is None:
            return 0.0

        lane_loc = wp.transform.location
        right = wp.transform.get_right_vector()
        diff = ego_loc - lane_loc

        return diff.x * right.x + diff.y * right.y

    def record(self, t, steer, throttle, brake, traction_state):
        speed = self._speed_kmh()
        lateral_error = self._lateral_error()

        yaw = self.ego.get_transform().rotation.yaw
        yaw_rate = 0.0
        if self.prev_yaw is not None:
            yaw_rate = (yaw - self.prev_yaw) / (1.0 / self.cfg.tick_hz)
        self.prev_yaw = yaw

        acc = 0.0
        jerk = 0.0
        if self.prev_speed is not None:
            acc = (speed - self.prev_speed) / (1.0 / self.cfg.tick_hz)
            if self.prev_acc is not None:
                jerk = (acc - self.prev_acc) / (1.0 / self.cfg.tick_hz)
        self.prev_speed = speed
        self.prev_acc = acc

        steer_rate = 0.0
        if self.prev_steer is not None:
            steer_rate = (steer - self.prev_steer) / (1.0 / self.cfg.tick_hz)
        self.prev_steer = steer

        wp = self.map.get_waypoint(
            self.ego.get_transform().location,
            project_to_road=True,
            lane_type=carla.LaneType.Driving,
        )

        lane_width = wp.lane_width if wp is not None else 3.5
        lane_departure = abs(lateral_error) > (lane_width / 2.0)

        self.rows.append(
            {
                "time_s": t,
                "traction": traction_state,
                "speed_kmh": speed,
                "lateral_error_m": lateral_error,
                "yaw_rate_deg_s": yaw_rate,
                "acc_kmh_s": acc,
                "jerk_kmh_s2": jerk,
                "steer": steer,
                "steer_rate": steer_rate,
                "throttle": throttle,
                "brake": brake,
                "lane_departure": int(lane_departure),
            }
        )

    def finalize(self):
        if not self.rows:
            print("[METRICS] No data recorded, skipping CSV write.")
            return

        with open(self.cfg.log_csv, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=self.rows[0].keys())
            writer.writeheader()
            writer.writerows(self.rows)
