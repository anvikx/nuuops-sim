from engine_sensor_port import EngineSensorPort
from navigation_rig import RULES, NavigationRig
from sensing_helpers import make_engine, make_laser, make_noiseless_sensor, robomo_world

from nuuops_sim.event import Arrived, GoingTo
from nuuops_sim.model import LaserScan, RobotBodySpec

# The plan from Stage to Lab Entrance is about 9.9 m. At 500 mm/s that is 20 s plus ramps and
# the turns, so 60 s is generous for a working robot and far too short for a stalled one.
TIME_BUDGET_S = 60.0
LASER = make_laser()
SPEC = RobotBodySpec(
    696.0, 500.0, 500.0, 210.0, 140.0, 250.0, 270.0, 300.0, 150.0, 1300.0, (LASER,)
)


def test_stage_to_lab_entrance_on_the_real_map_with_real_physics_and_scans() -> None:
    world = robomo_world()
    engine = make_engine(world, world.goal("Stage").pose, LASER)
    sensor = make_noiseless_sensor(LASER, engine)
    sensor.scan_now(0)

    def latest_scan(_name: str, _pose: object) -> LaserScan:
        return sensor.latest_scan()

    sensors = EngineSensorPort(engine, latest_scan)
    rig = NavigationRig(world, engine, SPEC, sensors, after_engine=sensor.step)

    rig.controller.go_to_goal("Lab Entrance")
    rig.run_until(Arrived, TIME_BUDGET_S)

    assert [type(event) for event in rig.listener.events] == [GoingTo, Arrived]
    goal = world.goal("Lab Entrance")
    pose = engine.true_pose()
    assert pose.distance_to(goal.pose) <= RULES.arrival_position_tolerance_mm
    assert abs(pose.heading_deg - goal.pose.heading_deg) <= RULES.arrival_heading_tolerance_deg
