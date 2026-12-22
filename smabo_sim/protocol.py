"""What the simulated smabo-mcu and phone exchange with the server.

Same handshake as the real devices (smabo-mcu's server_link.py, smabo-app's
ros_compat.dart): connect to ``ws://<server>:9090`` (smabo-app on the phone, or
smabo_server run on a PC), advertise what we publish, subscribe to what we read,
and say who we are. The tables come from smabo-protocol (protocol_gen.py,
generated).
"""

# Topic tables and protocol number, generated from smabo-protocol.
from .protocol_gen import (APP_ADVERTISE, APP_SUBSCRIBE, MCU_ADVERTISE,  # noqa: F401
                           MCU_SUBSCRIBE, PROTOCOL_VERSION)


def hello_msg(client: str, version: str, http_port: int = 0) -> dict:
    """``/hello`` (smabo_interfaces/Hello). ``client``: the name of what is simulated, so
    smabo-web treats it as that; ``http_port``: its REST API (0: none)."""
    return {"client": client, "version": f"{version} (smabo-sim)", "protocol": PROTOCOL_VERSION,
            "http_port": http_port}


def server_info_warning(msg: dict, client: str) -> str | None:
    """``/server/info`` → a warning when the server speaks another protocol, else None."""
    info = msg or {}
    protocol = info.get("protocol")
    if protocol is None or protocol == PROTOCOL_VERSION:
        return None
    return (f"protocol mismatch: server {info.get('server')} {info.get('version')} speaks "
            f"{protocol}, {client} speaks {PROTOCOL_VERSION}")


def parse_goal(msg: dict) -> tuple[str, dict] | None:
    """A command (``/speech/say`` …: an ``id`` and the arguments) -> (id, args); None without an id."""
    gid = (msg or {}).get("id")
    return (gid, msg) if isinstance(gid, str) and gid else None


def result_msg(gid: str, status: str, reason: str | None = None) -> dict:
    """The result of a command (``/speech/say/result`` …; smabo_interfaces/CommandResult)."""
    return {"id": gid, "status": status, **({} if reason is None else {"reason": reason})}
