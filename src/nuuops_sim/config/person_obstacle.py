from typing import Literal

from nuuops_sim.config.person_spec import PersonSpec


class PersonObstacle(PersonSpec):
    """A person who joins the run after the start, with the fields of a scenario person."""

    type: Literal["person"]
