import carla


class BlackIceZone:
    def __init__(self, world, ego, start_ahead_m, length_m):
        self.world = world
        self.map = world.get_map()
        self.ego = ego
        self.length_m = length_m

        ego_wp = self.map.get_waypoint(
            ego.get_transform().location,
            project_to_road=True,
            lane_type=carla.LaneType.Driving,
        )

        start_wp = ego_wp.next(start_ahead_m)[0]

        # Store lane identity (lane-aligned zone)
        self.road_id = start_wp.road_id
        self.lane_id = start_wp.lane_id

        # Store world-space start location (KEY FIX)
        self.start_loc = start_wp.transform.location

        # Activation control
        self.activated = False
        self._speed_reached_t = None

    def update_activation(self, speed_kmh, threshold_kmh, hold_s, sim_time):
        if self.activated:
            return

        if speed_kmh >= threshold_kmh:
            if self._speed_reached_t is None:
                self._speed_reached_t = sim_time
            elif sim_time - self._speed_reached_t >= hold_s:
                self.activated = True
                print(
                    f"[ICE] Activated at t={sim_time:.2f}s after reaching {threshold_kmh} km/h"
                )
        else:
            self._speed_reached_t = None

    def contains(self, world, loc):
        if not self.activated:
            return False

        wp = world.get_map().get_waypoint(
            loc,
            project_to_road=True,
            lane_type=carla.LaneType.Driving,
        )
        if wp is None:
            return False

        # Must still be on the same lane
        if wp.road_id != self.road_id or wp.lane_id != self.lane_id:
            return False

        # Distance-based containment (ROBUST)
        dist = loc.distance(self.start_loc)
        return 0.0 <= dist <= self.length_m
