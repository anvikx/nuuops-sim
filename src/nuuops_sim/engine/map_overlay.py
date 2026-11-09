from matplotlib.axes import Axes
from matplotlib.patches import Polygon

from nuuops_sim.engine.ir_sim_units import MM_PER_M, mm_to_m
from nuuops_sim.model import Pose, WorldModel

# Under the IR-SIM robot, rays and people (they draw at zorder 1 and up).
BACKGROUND_ZORDER = 0
POINT_SIZE = 1
POINT_COLOR = "black"
FORBIDDEN_COLOR = "red"
FORBIDDEN_ALPHA = 0.2
GOAL_MARKER = "*"
GOAL_COLOR = "tab:blue"
DOCK_MARKER = "s"
DOCK_COLOR = "tab:green"
MARKER_SIZE = 8
LABEL_FONT_SIZE = 7
LABEL_OFFSET_POINTS = (4, 4)


class MapOverlay:
    """Draws the map features IR-SIM does not draw: scan points, forbidden areas, goals, docks."""

    def draw(self, axes: Axes, world: WorldModel) -> None:
        points_m = world.points_mm / MM_PER_M
        axes.scatter(
            points_m[:, 0],
            points_m[:, 1],
            s=POINT_SIZE,
            c=POINT_COLOR,
            marker=".",
            linewidths=0,
            zorder=BACKGROUND_ZORDER,
        )

        for area in world.forbidden_areas:
            corners_m = [(mm_to_m(x_mm), mm_to_m(y_mm)) for x_mm, y_mm in area.corners_mm]
            axes.add_patch(
                Polygon(
                    corners_m,
                    closed=True,
                    color=FORBIDDEN_COLOR,
                    alpha=FORBIDDEN_ALPHA,
                    label=area.name,
                    zorder=BACKGROUND_ZORDER,
                )
            )

        for goal in world.goals:
            self._mark(axes, goal.name, goal.pose, GOAL_MARKER, GOAL_COLOR)
        for dock in world.docks:
            self._mark(axes, dock.name, dock.pose, DOCK_MARKER, DOCK_COLOR)

    def _mark(self, axes: Axes, name: str, pose: Pose, marker: str, color: str) -> None:
        x_m = mm_to_m(pose.x_mm)
        y_m = mm_to_m(pose.y_mm)
        axes.plot(
            x_m,
            y_m,
            marker=marker,
            color=color,
            markersize=MARKER_SIZE,
            zorder=BACKGROUND_ZORDER,
        )
        axes.annotate(
            name,
            (x_m, y_m),
            xytext=LABEL_OFFSET_POINTS,
            textcoords="offset points",
            fontsize=LABEL_FONT_SIZE,
            color=color,
        )
