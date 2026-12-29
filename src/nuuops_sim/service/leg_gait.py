import math

from numpy.random import Generator  # noqa: TID251 (type only, the stream is injected)

from nuuops_sim.model import ManualPersonSpec

# The swinging foot moves at most this many times the body travel, measured from the body.
# Steady walking needs 1. The rest lets a foot that a turn left behind catch up.
MAX_SWING_GAIN = 2.0
# A foot settles at twice the start speed of the walk, which is the speed it swings at
# there. The speed buttons do not change how fast a stopped person settles.
SETTLE_SPEED_GAIN = 2.0
# One tick of walking needs one support change. A step much shorter than the tick travel
# would need many, so past this count the feet ride with the body for the rest of the walk.
MAX_SUPPORT_CHANGES_PER_WALK = 8
# Feet this close across the heading have no left and right order.
SIDE_DEAD_BAND_MM = 1.0
# A swinging foot can turn half a circle in 360 mm of walking, about one step. An oval leg
# that turned with the key would show the laser another side from one tick to the next.
FOOT_TURN_DEG_PER_MM = 0.5
HALF_TURN_DEG = 180.0
FULL_TURN_DEG = 360.0
LEFT = 1.0
FIRST_FOOT = 0
SECOND_FOOT = 1

Point = tuple[float, float]


class LegGait:
    """Places two feet under a body that moves in the map.

    One foot is planted: it keeps its map position while the body passes over it. The
    other foot swings to the mirror point ahead of the body. When the planted foot is half
    a step behind the body, the feet change roles, and the next step gets its own length
    and spacing from the random stream. Only distance moves the feet, so a body that
    stands has feet that stand.

        heading ->
        swing     o - - - - > o      goes to the planted point, mirrored through the body
        body            +
        planted           x          fixed in the map, falls behind as the body moves

    Both feet stay within the foot reach of the body centre at all times. A foot that
    moves stays the smallest foot gap or more from the other foot, also when a turn puts
    one foot in the way of the other. At that gap the two leg outlines can touch, as real
    legs do.
    """

    def __init__(
        self,
        spec: ManualPersonSpec,
        x_mm: float,
        y_mm: float,
        heading_deg: float,
        random_stream: Generator,
    ) -> None:
        self._spec = spec
        self._random_stream = random_stream
        self._centre_mm = (x_mm, y_mm)
        self._heading_deg = heading_deg
        self._planted_foot = FIRST_FOOT
        self._half_step_mm = spec.step_length_mm / 2.0
        self._half_spacing_mm = spec.leg_spacing_mm / 2.0
        self._step_counts = [0, 0]
        self._foot_headings_deg = [heading_deg, heading_deg]
        self._feet_mm = [
            self._to_map(0.0, LEFT * self._half_spacing_mm),
            self._to_map(0.0, -LEFT * self._half_spacing_mm),
        ]

    @property
    def centre_mm(self) -> Point:
        return self._centre_mm

    @property
    def heading_deg(self) -> float:
        """Direction of the last walk. A body that stands keeps it."""
        return self._heading_deg

    @property
    def feet_mm(self) -> tuple[Point, Point]:
        return self._feet_mm[FIRST_FOOT], self._feet_mm[SECOND_FOOT]

    @property
    def foot_headings_deg(self) -> tuple[float, float]:
        """Direction of each foot. Only a foot that swings turns."""
        return self._foot_headings_deg[FIRST_FOOT], self._foot_headings_deg[SECOND_FOOT]

    @property
    def step_counts(self) -> tuple[int, int]:
        """How many times each foot has left the ground to walk on."""
        return self._step_counts[FIRST_FOOT], self._step_counts[SECOND_FOOT]

    def walk(self, dx_mm: float, dy_mm: float) -> None:
        """Moves the body by the displacement and turns it to face the same way."""
        remaining_mm = math.hypot(dx_mm, dy_mm)
        if remaining_mm == 0.0:
            return
        self._heading_deg = math.degrees(math.atan2(dy_mm, dx_mm))

        for _ in range(MAX_SUPPORT_CHANGES_PER_WALK):
            travel_mm = min(remaining_mm, self._planted_travel_left_mm())
            self._advance(travel_mm)
            remaining_mm -= travel_mm
            if remaining_mm <= 0.0:
                return
            self._start_step()

        self._ride(remaining_mm)

    def settle(self, dt_s: float) -> None:
        """Brings the feet side by side under a body that stands, one foot at a time."""
        slots_mm = self._stance_slots_mm()
        if (
            math.dist(slots_mm[self._swing_foot], self._feet_mm[self._planted_foot])
            < self._spec.min_foot_gap_mm
        ):
            # The planted foot stands on the place of the other foot, so it moves first.
            # Its own place is free: the two places are two smallest gaps apart or more.
            self._planted_foot = self._swing_foot

        swing_foot = self._swing_foot
        reach_mm = SETTLE_SPEED_GAIN * self._spec.walking_speed_mm_s * dt_s
        stepped_mm = _stepped_toward(self._feet_mm[swing_foot], slots_mm[swing_foot], reach_mm)
        self._feet_mm[swing_foot] = self._kept_off_planted_foot(stepped_mm)

        has_swing_landed = self._feet_mm[swing_foot] == slots_mm[swing_foot]
        planted_foot = self._planted_foot
        if has_swing_landed and self._feet_mm[planted_foot] != slots_mm[planted_foot]:
            self._planted_foot = swing_foot

    @property
    def _swing_foot(self) -> int:
        return SECOND_FOOT if self._planted_foot == FIRST_FOOT else FIRST_FOOT

    def _start_step(self) -> None:
        self._planted_foot = self._swing_foot
        self._step_counts[self._swing_foot] += 1
        spec = self._spec
        self._half_step_mm = self._varied(spec.step_length_mm, spec.step_length_variation_mm) / 2.0
        self._half_spacing_mm = (
            self._varied(spec.leg_spacing_mm, spec.leg_spacing_variation_mm) / 2.0
        )

    def _varied(self, nominal: float, variation: float) -> float:
        return nominal + self._random_stream.uniform(-variation, variation)

    def _planted_travel_left_mm(self) -> float:
        """How far the body can go on before the planted foot is half a step behind."""
        along_mm, lateral_mm = self._to_body(self._feet_mm[self._planted_foot])
        reach_mm = math.hypot(self._half_step_mm, self._half_spacing_mm)
        half_chord_mm = math.sqrt(max(reach_mm**2 - lateral_mm**2, 0.0))
        return max(along_mm + half_chord_mm, 0.0)

    def _advance(self, travel_mm: float) -> None:
        swing_foot = self._swing_foot
        swing_offset_mm = self._to_body(self._feet_mm[swing_foot])
        heading_rad = math.radians(self._heading_deg)
        self._centre_mm = (
            self._centre_mm[0] + travel_mm * math.cos(heading_rad),
            self._centre_mm[1] + travel_mm * math.sin(heading_rad),
        )
        # The foot moves in the body frame, from a point within reach to a point within
        # reach. A straight line between them cannot leave the reach circle.
        swing_offset_mm = _stepped_toward(
            swing_offset_mm, self._swing_target_mm(), MAX_SWING_GAIN * travel_mm
        )
        self._feet_mm[swing_foot] = self._kept_off_planted_foot(self._to_map(*swing_offset_mm))
        self._turn_swing_foot(travel_mm * FOOT_TURN_DEG_PER_MM)

    def _turn_swing_foot(self, max_turn_deg: float) -> None:
        foot_heading_deg = self._foot_headings_deg[self._swing_foot]
        # The shorter way round, from -180 to 180 degrees.
        turn_deg = (
            self._heading_deg - foot_heading_deg + HALF_TURN_DEG
        ) % FULL_TURN_DEG - HALF_TURN_DEG
        self._foot_headings_deg[self._swing_foot] = foot_heading_deg + min(
            max(turn_deg, -max_turn_deg), max_turn_deg
        )

    def _kept_off_planted_foot(self, point_mm: Point) -> Point:
        """The point itself, or a near point that keeps the smallest gap.

        The point must be within the foot reach, and the result is within it too.
        """
        planted_mm = self._feet_mm[self._planted_foot]
        gap_mm = math.dist(point_mm, planted_mm)
        # Two feet on one point have no direction to part in.
        if gap_mm >= self._spec.min_foot_gap_mm or gap_mm == 0.0:
            return point_mm

        ratio = self._spec.min_foot_gap_mm / gap_mm
        pushed_mm = (
            planted_mm[0] + (point_mm[0] - planted_mm[0]) * ratio,
            planted_mm[1] + (point_mm[1] - planted_mm[1]) * ratio,
        )
        reach_mm = self._spec.foot_reach_mm
        if math.dist(pushed_mm, self._centre_mm) <= reach_mm:
            return pushed_mm

        pulled_back_mm = _stepped_toward(self._centre_mm, pushed_mm, reach_mm)
        if math.dist(pulled_back_mm, planted_mm) >= self._spec.min_foot_gap_mm:
            return pulled_back_mm

        # Previously the foot always came straight back to the body here, which can end
        # nearer to the planted foot than the gap. The two circles cross, so take a crossing point.
        return self._reach_edge_off_planted_foot(pushed_mm)

    def _reach_edge_off_planted_foot(self, point_mm: Point) -> Point:
        """Of the two points at full reach and the smallest gap off the planted foot, the nearer.

        The caller makes sure that the reach circle about the body centre and the gap
        circle about the planted foot cross.
        """
        centre_mm = self._centre_mm
        planted_mm = self._feet_mm[self._planted_foot]
        reach_mm = self._spec.foot_reach_mm
        planted_distance_mm = math.dist(centre_mm, planted_mm)
        toward_planted = (
            (planted_mm[0] - centre_mm[0]) / planted_distance_mm,
            (planted_mm[1] - centre_mm[1]) / planted_distance_mm,
        )
        # Circle to circle crossing: the chord is this far from the body centre, and each
        # crossing point is half a chord to the side of the line between the two centres.
        chord_distance_mm = (
            reach_mm**2 - self._spec.min_foot_gap_mm**2 + planted_distance_mm**2
        ) / (2.0 * planted_distance_mm)
        half_chord_mm = math.sqrt(max(reach_mm**2 - chord_distance_mm**2, 0.0))
        crossings_mm = [
            (
                centre_mm[0] + chord_distance_mm * toward_planted[0] - side * toward_planted[1],
                centre_mm[1] + chord_distance_mm * toward_planted[1] + side * toward_planted[0],
            )
            for side in (half_chord_mm, -half_chord_mm)
        ]
        return min(crossings_mm, key=lambda crossing_mm: math.dist(crossing_mm, point_mm))

    def _ride(self, travel_mm: float) -> None:
        heading_rad = math.radians(self._heading_deg)
        shift_mm = (travel_mm * math.cos(heading_rad), travel_mm * math.sin(heading_rad))
        self._centre_mm = (self._centre_mm[0] + shift_mm[0], self._centre_mm[1] + shift_mm[1])
        self._feet_mm = [(x_mm + shift_mm[0], y_mm + shift_mm[1]) for x_mm, y_mm in self._feet_mm]

    def _swing_target_mm(self) -> Point:
        """Body frame point the swinging foot goes to: the planted foot, mirrored."""
        planted_along_mm, _ = self._to_body(self._feet_mm[self._planted_foot])
        along_mm = min(max(-planted_along_mm, -self._half_step_mm), self._half_step_mm)
        return along_mm, -self._planted_side() * self._half_spacing_mm

    def _stance_slots_mm(self) -> list[Point]:
        """Map point of each foot when the person stands, in foot order."""
        planted_lateral_mm = self._planted_side() * self._spec.leg_spacing_mm / 2.0
        slots_mm = [self._centre_mm, self._centre_mm]
        slots_mm[self._planted_foot] = self._to_map(0.0, planted_lateral_mm)
        slots_mm[self._swing_foot] = self._to_map(0.0, -planted_lateral_mm)
        return slots_mm

    def _planted_side(self) -> float:
        """1.0 when the planted foot is to the left of the swinging foot, -1.0 when right.

        The side comes from the order of the two feet across the heading, not from the
        body axis. After a turn both feet can be on one side of the axis, and the
        swinging foot would have to pass through the planted foot to change the order.
        """
        _, planted_lateral_mm = self._to_body(self._feet_mm[self._planted_foot])
        _, swing_lateral_mm = self._to_body(self._feet_mm[self._swing_foot])
        lead_mm = planted_lateral_mm - swing_lateral_mm
        if abs(lead_mm) > SIDE_DEAD_BAND_MM:
            return math.copysign(LEFT, lead_mm)
        return LEFT

    def _to_body(self, point_mm: Point) -> Point:
        """Offset from the body centre as (along the heading, to the left of it)."""
        heading_rad = math.radians(self._heading_deg)
        offset_x_mm = point_mm[0] - self._centre_mm[0]
        offset_y_mm = point_mm[1] - self._centre_mm[1]
        return (
            offset_x_mm * math.cos(heading_rad) + offset_y_mm * math.sin(heading_rad),
            -offset_x_mm * math.sin(heading_rad) + offset_y_mm * math.cos(heading_rad),
        )

    def _to_map(self, along_mm: float, lateral_mm: float) -> Point:
        heading_rad = math.radians(self._heading_deg)
        return (
            self._centre_mm[0]
            + along_mm * math.cos(heading_rad)
            - lateral_mm * math.sin(heading_rad),
            self._centre_mm[1]
            + along_mm * math.sin(heading_rad)
            + lateral_mm * math.cos(heading_rad),
        )


def _stepped_toward(point_mm: Point, target_mm: Point, max_step_mm: float) -> Point:
    """The target itself when it is within the step, so a caller can test arrival with ==."""
    distance_mm = math.dist(point_mm, target_mm)
    if distance_mm <= max_step_mm:
        return target_mm
    ratio = max_step_mm / distance_mm
    return (
        point_mm[0] + (target_mm[0] - point_mm[0]) * ratio,
        point_mm[1] + (target_mm[1] - point_mm[1]) * ratio,
    )
