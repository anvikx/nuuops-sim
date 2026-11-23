# MQTT telemetry

With `--mqtt-url`, the sim publishes the robot telemetry to an MQTT broker over TLS, with a username and password, like the robot. Publishing runs on the paho network thread, so the tick loop never waits on the broker, and a run gives the same result with or without MQTT.

| Topic                                           | Payload                                                                | When                                                                                          |
| ----------------------------------------------- | ---------------------------------------------------------------------- | --------------------------------------------------------------------------------------------- |
| `itk/dt/robot/status`                           | `upd`, `status`, `state_of_charge`, `temperature` (`-127` when absent) | Every 0.2 s                                                                                   |
| `itk/dt/robot/pose`                             | `upd`, `x`, `y` (mm), `th` (degrees)                                   | Every 0.13 s while the robot moves, at once when a move starts, and once when it ends         |
| `itk/dt/dataStore/value/LaserLocalizationScore` | `upd`, `value` (percent as text, for example `"47"`)                   | At the interval a client asks for on `itk/cmd/dataStore/subscribe/req/LaserLocalizationScore` |

`upd` is wall time in epoch ms, and it rises on each topic. The rates, the status words and the score format are assumed until they are recorded from the robot broker.

Local broker, one time setup (needs Docker and OpenSSL 3 or later. macOS ships LibreSSL, so use `brew install openssl`):

```sh
NUUOPS_SIM_MQTT_USERNAME=sim NUUOPS_SIM_MQTT_PASSWORD='<password>' docker/mqtt/make-secrets.sh
docker compose -f docker/compose.yaml --profile mqtt up -d mosquitto
```

Stop it with `docker compose -f docker/compose.yaml --profile mqtt down`. Without `--profile mqtt`, `down` leaves the broker running.

The script writes a CA, a server certificate (SANs `127.0.0.1`, `localhost`, `mosquitto`) and the password file to `docker/mqtt/secrets/`, which git ignores. It deletes the CA key after it signs, because the broker mounts that folder. For a new certificate, delete the folder and run the script again. The broker listens on `127.0.0.1:8883` only. Set `NUUOPS_SIM_MQTT_PORT` when 8883 is taken, for example by an ssh tunnel to the robot.

```sh
NUUOPS_SIM_MQTT_USERNAME=sim NUUOPS_SIM_MQTT_PASSWORD='<password>' \
  uv run nuuops-sim --mqtt-url mqtts://127.0.0.1:8883
```

NuuOps connects with `MQTT_HOST=127.0.0.1`, `MQTT_PORT=8883`, the same `MQTT_USERNAME` and `MQTT_PASSWORD`, and `MQTT_TRUST_SELF_SIGNED=true`.

NuuOps asks for the localization score once, when it connects, and the request is not retained. After a sim restart, restart NuuOps (or the broker) so it asks again. The sim ignores an interval below 100 ms. On shutdown the sim waits at most 2 s for the MQTT thread.

Broker round trip test, with the broker up:

```sh
NUUOPS_SIM_MQTT_TEST_URL=mqtts://127.0.0.1:8883 NUUOPS_SIM_MQTT_USERNAME=sim \
  NUUOPS_SIM_MQTT_PASSWORD='<password>' uv run pytest -m broker tests/broker --no-cov
```
