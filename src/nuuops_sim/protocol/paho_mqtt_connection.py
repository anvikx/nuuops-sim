import logging
import queue
import threading

from paho.mqtt.client import (
    Client,
    ConnectFlags,
    DisconnectFlags,
    MQTTMessage,
    MQTTv5,
)
from paho.mqtt.enums import CallbackAPIVersion
from paho.mqtt.properties import Properties
from paho.mqtt.reasoncodes import ReasonCode

from nuuops_sim.protocol.mqtt_connection import MqttConnection
from nuuops_sim.protocol.mqtt_message import MqttMessage
from nuuops_sim.protocol.mqtt_settings import MqttSettings

_LOG = logging.getLogger(__name__)
KEEPALIVE_S = 30
# Shutdown waits this long for the paho thread, then leaves it (a daemon) to end with the process.
STOP_TIMEOUT_S = 2.0
RECONNECT_MIN_DELAY_S = 1
RECONNECT_MAX_DELAY_S = 30
TELEMETRY_QOS = 0
# QoS 1, the QoS NuuOps sends its score request with, so a request is not lost in a session.
REQUEST_QOS = 1
# Only score requests arrive, one per NuuOps connect. The bound stops a flood from growing it.
INCOMING_CAPACITY = 16


class PahoMqttConnection(MqttConnection):
    """MqttConnection on paho-mqtt, MQTT v5 over TLS. The only module that imports paho.

    paho runs the socket in its own thread (loop_start). publish() only queues the packet, and
    received messages wait in a bounded queue until the tick loop takes them.

    ponytail: paho does not bound its QoS 0 out queue. A stuck socket is dropped after 1.5 x
    KEEPALIVE_S, which caps it at about 45 s of telemetry. Add a backlog check if a slow broker
    shows up.
    """

    def __init__(self, settings: MqttSettings, subscribed_topics: tuple[str, ...]) -> None:
        self._settings = settings
        self._subscribed_topics = subscribed_topics
        self._incoming: queue.Queue[MqttMessage] = queue.Queue(maxsize=INCOMING_CAPACITY)
        self._client = self._new_client()

    def start(self) -> None:
        settings = self._settings
        self._client.connect_async(
            settings.host, settings.port, keepalive=KEEPALIVE_S, clean_start=True
        )
        # The paho thread also retries the first connect, so a broker that starts late is fine.
        self._client.loop_start()

    def stop(self) -> None:
        self._client.disconnect()
        # loop_stop() joins the paho thread, and a TLS handshake that never ends holds that
        # thread for KEEPALIVE_S. loop_stop() first tells the thread to end, so join from a
        # helper with a bound and let a stuck thread end with the process.
        stopper = threading.Thread(target=self._client.loop_stop, name="mqtt-stop", daemon=True)
        stopper.start()
        stopper.join(STOP_TIMEOUT_S)
        if stopper.is_alive():
            _LOG.warning("MQTT thread still busy after %s s, the process ends it", STOP_TIMEOUT_S)

    def publish(self, topic: str, payload: bytes) -> None:
        # While the connection is down paho drops QoS 0: a late pose is worse than none. The
        # connect callbacks log the connection state, not once per dropped message.
        self._client.publish(topic, payload, qos=TELEMETRY_QOS, retain=False)

    def take_messages(self) -> list[MqttMessage]:
        messages: list[MqttMessage] = []
        while True:
            try:
                messages.append(self._incoming.get_nowait())
            except queue.Empty:
                return messages

    def _new_client(self) -> Client:
        settings = self._settings
        client = Client(CallbackAPIVersion.VERSION2, client_id=settings.client_id, protocol=MQTTv5)
        client.username_pw_set(settings.username, settings.password)
        # Verifies the broker certificate and its host name against ca_file.
        client.tls_set(ca_certs=str(settings.ca_file))
        client.reconnect_delay_set(RECONNECT_MIN_DELAY_S, RECONNECT_MAX_DELAY_S)
        client.on_connect = self._on_connect
        client.on_connect_fail = self._on_connect_fail
        client.on_disconnect = self._on_disconnect
        client.on_message = self._on_message
        return client

    def _on_connect(
        self,
        client: Client,
        _userdata: object,
        _flags: ConnectFlags,
        reason_code: ReasonCode,
        _properties: Properties | None,
    ) -> None:
        if reason_code.is_failure:
            _LOG.warning("MQTT broker refused the connection: %s", reason_code)
            return
        _LOG.info("MQTT connected to %s", self._settings.broker_address())
        # clean_start: the broker forgets the subscriptions, so subscribe on every connect.
        for topic in self._subscribed_topics:
            client.subscribe(topic, qos=REQUEST_QOS)

    def _on_connect_fail(self, _client: Client, _userdata: object) -> None:
        # paho gives no reason here. Refused, timed out and a failed TLS check all land here.
        _LOG.warning(
            "MQTT cannot reach %s (connect refused, timed out or TLS failed), paho tries again",
            self._settings.broker_address(),
        )

    def _on_disconnect(
        self,
        _client: Client,
        _userdata: object,
        _flags: DisconnectFlags,
        reason_code: ReasonCode,
        _properties: Properties | None,
    ) -> None:
        if not reason_code.is_failure:
            _LOG.info("MQTT disconnected")
            return
        _LOG.warning("MQTT connection lost (%s), paho connects again", reason_code)

    def _on_message(self, _client: Client, _userdata: object, message: MQTTMessage) -> None:
        try:
            self._incoming.put_nowait(MqttMessage(message.topic, message.payload))
        except queue.Full:
            _LOG.warning("MQTT incoming queue full, dropped a message on %s", message.topic)
