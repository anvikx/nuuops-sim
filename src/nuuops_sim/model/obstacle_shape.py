from nuuops_sim.model.circle_shape import CircleShape
from nuuops_sim.model.outline_shape import OutlineShape
from nuuops_sim.model.rectangle_shape import RectangleShape

ObstacleShape = CircleShape | OutlineShape | RectangleShape
