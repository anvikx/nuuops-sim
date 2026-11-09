from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class FiwareEntityIds:
    """Entity identity of the robot and its three sensors.

    NuuOps hard codes only the microphone id (SP22:001). Air sensors are found by type and
    refParentEntity, so any number works for them.
    """

    parent_robot_id: str = "urn:ngsi-ld:Nuusku:001"
    status_robot_id: str = "urn:ngsi-ld:Robot:LD-90:001"
    gmw87_id: str = "urn:ngsi-ld:AirQualitySensor:GMW87:001"
    sen5x_scd41_id: str = "urn:ngsi-ld:AirQualitySensor:SEN5X_SCD41:001"
    microphone_id: str = "urn:ngsi-ld:Microphone:SP22:001"
