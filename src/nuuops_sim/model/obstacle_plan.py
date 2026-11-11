from nuuops_sim.model.box_placement import BoxPlacement
from nuuops_sim.model.cart_plan import CartPlan
from nuuops_sim.model.person_plan import PersonPlan

ObstaclePlan = BoxPlacement | PersonPlan | CartPlan
