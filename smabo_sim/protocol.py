"""What the simulated ESP32 and phone exchange with the server.

Same handshake as the real devices (smabo-esp32's server_link.py, smabo-app's
ros_compat.dart): connect to ``ws://<server>:9090/`` (smabo-app on the phone,
or smabo_hub run on a PC), advertise what we publish, subscribe to what we
read, publish with the source prefix. The tables come from smabo-protocol
(protocol_gen.py, generated).
"""

import json

# Topic tables and protocol number, generated from smabo-protocol.
from .protocol_gen import (APP_ADVERTISE, APP_PREFIX, APP_SUBSCRIBE,  # noqa: F401
                           ESP32_ADVERTISE, ESP32_PREFIX, ESP32_SUBSCRIBE, PROTOCOL_VERSION)

SERVER_PATH = "/"   # config "server.path" overrides


def hello_msg(client: str, version: str) -> dict:
    """``/hello`` payload (std_msgs/String) for ``client`` ("smabo-sim (esp32)" …)."""
    return {"data": json.dumps({"protocol": PROTOCOL_VERSION, "client": client,
                                "version": version})}


def server_info(msg: dict) -> dict:
    """The JSON inside ``/server/info`` ({} when it is not readable)."""
    try:
        info = json.loads((msg or {}).get("data") or "{}")
    except (TypeError, ValueError):
        return {}
    return info if isinstance(info, dict) else {}


def server_info_warning(msg: dict, client: str) -> str | None:
    """``/server/info`` → a warning when the server speaks another protocol, else None."""
    info = server_info(msg)
    protocol = info.get("protocol")
    if protocol is None or protocol == PROTOCOL_VERSION:
        return None
    return (f"protocol mismatch: server {info.get('server')} {info.get('version')} speaks "
            f"{protocol}, {client} speaks {PROTOCOL_VERSION}")
