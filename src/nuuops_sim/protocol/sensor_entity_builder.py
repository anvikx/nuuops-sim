from datetime import UTC, datetime

from nuuops_sim.model.robot_telemetry import RobotTelemetry
from nuuops_sim.protocol.fiware_entity_ids import FiwareEntityIds

JsonObject = dict[str, object]

_AIR_TYPE = "AirQualitySensor"
_MICROPHONE_TYPE = "Microphone"
_ROBOT_TYPE = "Robot"


class SensorEntityBuilder:
    """Turns one telemetry snapshot into the NGSI-LD entities NuuOps reads. Pure, no I/O."""

    def __init__(self, entity_ids: FiwareEntityIds) -> None:
        self._ids = entity_ids

    def sensor_entities(self, telemetry: RobotTelemetry, observed_at: datetime) -> list[JsonObject]:
        reading = telemetry.environment
        stamp = self._iso_utc(observed_at)
        return [
            self._entity(
                self._ids.gmw87_id,
                _AIR_TYPE,
                stamp,
                {
                    "co2_value": reading.co2_ppm,
                    "temperature_value": reading.temperature_deg_c,
                    "humidity_value": reading.relative_humidity_percent,
                },
            ),
            self._entity(
                self._ids.sen5x_scd41_id,
                _AIR_TYPE,
                stamp,
                {
                    "SCD41_CO2_value": reading.co2_ppm,
                    "SCD41_temperature_value": reading.temperature_deg_c,
                    "SCD41_humidity_value": reading.relative_humidity_percent,
                    "voc_value": reading.voc_index,
                },
            ),
            self._entity(
                self._ids.microphone_id,
                _MICROPHONE_TYPE,
                stamp,
                {"db_value": reading.sound_level_dba},
            ),
        ]

    def robot_seed(self, observed_at: datetime) -> JsonObject:
        """The Robot entity NuuOps updates but never creates. Zero values until it writes."""
        stamp = self._iso_utc(observed_at)
        return {
            "id": self._ids.status_robot_id,
            "type": _ROBOT_TYPE,
            "robot_position": self._property([0.0, 0.0, 0.0], stamp),
            "robot_charge": self._property(0.0, stamp),
        }

    def _entity(
        self,
        entity_id: str,
        entity_type: str,
        stamp: str,
        values: dict[str, float],
    ) -> JsonObject:
        entity: JsonObject = {"id": entity_id, "type": entity_type}
        for name, value in values.items():
            entity[name] = self._property(value, stamp)
        entity["refParentEntity"] = {
            "type": "Relationship",
            "object": self._ids.parent_robot_id,
        }
        return entity

    @staticmethod
    def _property(value: object, stamp: str) -> JsonObject:
        return {"type": "Property", "value": value, "observedAt": stamp}

    @staticmethod
    def _iso_utc(moment: datetime) -> str:
        return moment.astimezone(UTC).isoformat(timespec="milliseconds").replace("+00:00", "Z")
