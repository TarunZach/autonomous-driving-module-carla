import carla


class BlackIceZone:
    """
    Lane-aligned ice zone defined by waypoint arc-length s on the ego's current road/lane.

    Guarantees:
    - zone is on the same lane as ego at spawn time
    - starts a few meters ahead, so you see dry first, then ice
    """

    def __init__(
        self,
        world: carla.World,
        ego: carla.Vehicle,
        start_ahead_m: float,
        length_m: float,
    ):
        m = world.get_map()
        ego_wp = m.get_waypoint(
            ego.get_transform().location,
            project_to_road=True,
            lane_type=carla.LaneType.Driving,
        )
        if ego_wp is None:
            raise RuntimeError("Could not create ice zone: ego not on a driving lane")

        start_wp_list = ego_wp.next(start_ahead_m)
        if not start_wp_list:
            start_wp = ego_wp
        else:
            start_wp = start_wp_list[0]

        end_wp_list = start_wp.next(length_m)
        end_wp = end_wp_list[0] if end_wp_list else start_wp

        self.road_id = start_wp.road_id
        self.lane_id = start_wp.lane_id
        self.s_start = start_wp.s
        self.s_end = end_wp.s

    def contains(self, world: carla.World, loc: carla.Location) -> bool:
        wp = world.get_map().get_waypoint(
            loc, project_to_road=True, lane_type=carla.LaneType.Driving
        )
        if wp is None:
            return False
        if wp.road_id != self.road_id or wp.lane_id != self.lane_id:
            return False
        # Handle wrap/ordering edge cases simply
        if self.s_start <= self.s_end:
            return self.s_start <= wp.s <= self.s_end
        return wp.s >= self.s_start or wp.s <= self.s_end  # rare loop case
