from datetime import UTC, datetime, timedelta, timezone

from sensor_telemetry_factory import telemetry_with

from nuuops_sim.model.environment_reading import EnvironmentReading
from nuuops_sim.protocol.fiware_entity_ids import FiwareEntityIds
from nuuops_sim.protocol.sensor_entity_builder import SensorEntityBuilder

OBSERVED_AT = datetime(2026, 11, 9, 10, 0, 5, 250_000, tzinfo=UTC)
STAMP = "2026-11-09T10:00:05.250Z"
PARENT = {"type": "Relationship", "object": "urn:ngsi-ld:Nuusku:001"}


def prop(value: float) -> dict[str, object]:
    return {"type": "Property", "value": value, "observedAt": STAMP}


ENVIRONMENT = EnvironmentReading(
    co2_ppm=612.5,
    temperature_deg_c=21.4,
    relative_humidity_percent=38.0,
    voc_index=101.0,
    sound_level_dba=47.5,
)


def test_sensor_entities_match_what_nuuops_reads_exactly() -> None:
    builder = SensorEntityBuilder(FiwareEntityIds())

    entities = builder.sensor_entities(telemetry_with(ENVIRONMENT), OBSERVED_AT)

    assert entities == [
        {
            "id": "urn:ngsi-ld:AirQualitySensor:GMW87:001",
            "type": "AirQualitySensor",
            "co2_value": prop(612.5),
            "temperature_value": prop(21.4),
            "humidity_value": prop(38.0),
            "refParentEntity": PARENT,
        },
        {
            "id": "urn:ngsi-ld:AirQualitySensor:SEN5X_SCD41:001",
            "type": "AirQualitySensor",
            "SCD41_CO2_value": prop(612.5),
            "SCD41_temperature_value": prop(21.4),
            "SCD41_humidity_value": prop(38.0),
            "voc_value": prop(101.0),
            "refParentEntity": PARENT,
        },
        {
            "id": "urn:ngsi-ld:Microphone:SP22:001",
            "type": "Microphone",
            "db_value": prop(47.5),
            "refParentEntity": PARENT,
        },
    ]


def test_observed_at_is_utc_whatever_the_clock_zone() -> None:
    # NuuOps parses with Instant.parse, so a +02:00 offset would shift the sample time.
    helsinki = timezone(timedelta(hours=2))
    builder = SensorEntityBuilder(FiwareEntityIds())

    entities = builder.sensor_entities(
        telemetry_with(ENVIRONMENT),
        OBSERVED_AT.astimezone(helsinki),
    )

    assert entities[2]["db_value"] == prop(47.5)


def test_robot_seed_has_the_attributes_nuuops_updates() -> None:
    seed = SensorEntityBuilder(FiwareEntityIds()).robot_seed(OBSERVED_AT)

    assert seed["id"] == "urn:ngsi-ld:Robot:LD-90:001"
    assert seed["robot_position"] == prop_list([0.0, 0.0, 0.0])
    assert seed["robot_charge"] == prop(0.0)


def prop_list(value: list[float]) -> dict[str, object]:
    return {"type": "Property", "value": value, "observedAt": STAMP}
