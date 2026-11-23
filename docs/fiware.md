# FIWARE writer

With `--orion-url`, the sim writes NGSI-LD entities to Orion-LD every 5 s of virtual time, through the batch upsert endpoint. A failed request is logged, and the next period tries again.

Entities:

* `urn:ngsi-ld:Nuusku:001`
* `urn:ngsi-ld:Robot:LD-90:001`
* `urn:ngsi-ld:AirQualitySensor:GMW87:001`
* `urn:ngsi-ld:AirQualitySensor:SEN5X_SCD41:001`
* `urn:ngsi-ld:Microphone:SP22:001`

`docker/compose.yaml` starts a local FIWARE stack: Orion-LD, MongoDB, a JSON-LD context server, QuantumLeap, CrateDB, and a one shot job that creates the QuantumLeap subscription. The Orion-LD and QuantumLeap images are amd64 only.
