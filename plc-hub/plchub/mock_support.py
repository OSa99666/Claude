"""Helper for the mock PLCs (not for the simulations): a PLC reads tags whose simulation is not running as bad quality.
A real PLC (CODESYS) just sees the quality; the simple mock PLCs would crash on it, so they read 0 / False instead."""
from __future__ import annotations

from plchub import config


def client(url: str, sim: str):
    """OPC UA client for a mock PLC.  Its session name tells the hub that this is the mock PLC of ``sim``: while it is connected the hub refuses
    writes of any other client (a real PLC) to that simulation's PLC -> sim tags, so the mock and a real PLC cannot fight over them."""
    from asyncua import Client
    c = Client(url)
    c.description = config.MOCK_MARK + sim
    return c


def tolerate_bad_quality() -> None:
    from asyncua.common.node import Node
    from asyncua.ua.uaerrors import BadNoCommunication
    if getattr(Node, "_plchub_tolerant", False):
        return
    orig = Node.read_value

    async def read_value(self):
        try:
            return await orig(self)
        except BadNoCommunication:
            return 0

    Node.read_value = read_value
    Node._plchub_tolerant = True
