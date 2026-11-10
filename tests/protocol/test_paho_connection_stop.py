import socket
import threading
from pathlib import Path

from nuuops_sim.protocol.mqtt_settings import MqttSettings
from nuuops_sim.protocol.paho_mqtt_connection import STOP_TIMEOUT_S, PahoMqttConnection

# Public certificate only, its key was deleted: tls_set needs a CA it can load, nothing more.
CA_FILE = Path(__file__).with_name("unit_test_ca.crt")
SECRET = "unit-test-secret"  # noqa: S105
ACCEPT_TIMEOUT_S = 5.0
JOIN_MARGIN_S = 1.0


def test_stop_is_bounded_when_the_tls_handshake_hangs() -> None:
    # An ssh tunnel to a dead robot accepts TCP and never answers TLS. paho then waits
    # KEEPALIVE_S in the handshake, and shutdown must not wait with it.
    with socket.create_server(("127.0.0.1", 0)) as listener:
        listener.settimeout(ACCEPT_TIMEOUT_S)
        port = listener.getsockname()[1]
        connection = PahoMqttConnection(MqttSettings("127.0.0.1", port, "sim", SECRET, CA_FILE), ())
        connection.start()
        accepted, _ = listener.accept()

        with accepted:
            stopper = threading.Thread(target=connection.stop)
            stopper.start()
            stopper.join(STOP_TIMEOUT_S + JOIN_MARGIN_S)

            assert not stopper.is_alive()
