"""Real OPC UA round trip (standalone mode): the mock PLC (PLC side of the cell) <-> Simulator server, plus the Godot UI link."""
import asyncio
import json
import socket

from asyncua import Client, ua

from robotsim import config, mock_plc
from robotsim.model import READY, READY_FOR_PROCESSING
from robotsim.opcua_server import PLC_TO_SIM, SIM_TO_PLC
from robotsim.sim import Simulator

EP, CMD_PORT = "opc.tcp://127.0.0.1:48560", 49883


def send_ui(**kw):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.sendto(json.dumps(kw).encode(), ("127.0.0.1", CMD_PORT))
    s.close()


def test_tag_lists():
    assert len(PLC_TO_SIM) == 7 and len(SIM_TO_PLC) == 9
    for t in ("R_YH11", "R_YH01", "R_YL01", "R_YH02", "R_YL02", "R_YR", "R_YG"):
        assert t in PLC_TO_SIM
    for t in ("R_XGH11", "R_XGH01", "R_XGL01", "R_XGH02", "R_XGL02", "R_BH01", "R_BH02", "R_XR", "R_XG"):
        assert t in SIM_TO_PLC


async def scenario():
    cfg = config.load()
    cfg["opcua"]["mode"] = "standalone"                 # own server on a test port (the hub mode is tested in plc-hub)
    cfg["opcua"]["endpoint"] = EP
    cfg["visual"].update(enabled=False, command_port=CMD_PORT)
    cfg["robot"].update(rotation_time_s=1.0, extend_time_s=1.0, processing_time_s=1.0)
    sim = Simulator(cfg)
    task = asyncio.create_task(sim.run())
    for _ in range(100):
        try:
            c = Client(EP)
            await c.connect()
            break
        except Exception:
            await asyncio.sleep(0.2)
    else:
        raise RuntimeError("server did not start")
    try:
        idx = await c.get_namespace_index(cfg["opcua"]["namespace_uri"])
        N = lambda n: c.get_node(ua.NodeId(n, idx))
        for n in PLC_TO_SIM:
            vt = await N(n).read_data_type_as_variant_type()
            assert vt == PLC_TO_SIM[n][1]
        for n in SIM_TO_PLC:
            vt = await N(n).read_data_type_as_variant_type()
            assert vt == SIM_TO_PLC[n][1]
        await asyncio.sleep(0.4)
        assert await N("R_XG").read_value() == READY and await N("R_XR").read_value() == READY_FOR_PROCESSING   # robot waits for the PLC
        # fast gripper / holder for the test, then let the PLC program work
        send_ui(gripper_t_high=0.3, gripper_t_low=0.3, holder_t_high=0.3, holder_t_low=0.3, gripper_ad_low=0.0, gripper_ad_high=0.0,
                holder_ad_low=0.0, holder_ad_high=0.0, anim_trigger=0.005)
        await c.disconnect()
        await mock_plc.run(EP, cfg["opcua"]["namespace_uri"], duration=22.0)
        assert sim.cell.cycles >= 1 and sim.cell.item_count >= 1, (sim.cell.cycles, sim.cell.item_count)
        # UI: reset
        send_ui(reset_seq=0)
        await asyncio.sleep(0.1)
        send_ui(reset_seq=1)
        await asyncio.sleep(0.3)
        assert sim.cell.state == READY and not sim.cell.items()
    finally:
        try:
            await c.disconnect()
        except Exception:
            pass
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass


def test_round_trip():
    asyncio.run(scenario())
