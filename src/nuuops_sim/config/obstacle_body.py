from typing import Annotated

from pydantic import Field

from nuuops_sim.config.box_obstacle import BoxObstacle
from nuuops_sim.config.cart_obstacle import CartObstacle
from nuuops_sim.config.person_obstacle import PersonObstacle

ObstacleBody = Annotated[BoxObstacle | PersonObstacle | CartObstacle, Field(discriminator="type")]
