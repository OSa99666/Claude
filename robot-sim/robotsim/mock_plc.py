"""Stand-in for the PLC: the PLC side of the robot cell (see plc.py) through the OPC UA IO.

It answers the robot's requests (R_XR): opens / closes the gripper and the holder, runs the transport motor and reports its states in R_YR.
"""
from __future__ import annotations

import argparse
import asyncio
import logging

from asyncua import Client, ua
from plchub import config as hubcfg, mock_support

from . import config as cfgmod
from .opcua_server import ALL, PLC_TO_SIM, SIM_TO_PLC
from .plc import CellPlc

mock_support.tolerate_bad_quality()      # a tag of a simulation that is not running reads 0 instead of raising

log = logging.getLogger("mock_plc")


async def run(url: str, namespace: str, duration: float | None = None):
    async with mock_support.client(url, "robot") as c:
        idx = await c.get_namespace_index(namespace)
        N = lambda n: c.get_node(ua.NodeId(n, idx))
        plc = CellPlc()
        loop = asyncio.get_running_loop()
        t0 = last = loop.time()
        prev: dict = {}
        dt = 0.02
        while duration is None or loop.time() - t0 < duration:
            inp = {name[2:]: await N(name).read_value() for name in SIM_TO_PLC}
            out = plc.step(dt, inp)
            for short, val in out.items():
                tag = "R_" + short
                vt = ALL[tag][1]
                val = bool(val) if vt == ua.VariantType.Boolean else int(val)
                if prev.get(tag) != val:
                    await N(tag).write_value(ua.DataValue(ua.Variant(val, vt)))
                    prev[tag] = val
            if loop.time() - last > 5:
                last = loop.time()
                log.info("robot state %d, robot asks %d, PLC answers %d", int(inp["XG"]), int(inp["XR"]), plc.yr)
            await asyncio.sleep(dt)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default=None)
    a = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s")
    logging.getLogger("asyncua").setLevel(logging.WARNING)
    cfg = cfgmod.load()
    url0, ns_uri = hubcfg.plc_target(cfg)
    try:
        asyncio.run(run(a.url or url0, ns_uri))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
