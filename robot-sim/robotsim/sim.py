"""Robot cell simulator main loop: robot model + OPC UA IO + Godot UI link.

    PLC (OPC UA client) --R_Y*--> [this process] --R_X*, R_B*--> PLC
                                     ^   |
          UDP commands (9883)        |   v UDP state (9882)
                                     Godot UI / 3D view
"""
from __future__ import annotations

import argparse
import asyncio
import json
import logging
import math
import socket
import time

from . import config as cfgmod
from .model import STATE_NAMES, Params, RobotCell
from .opcua_server import SimServer
from .ui_link import UiLink

log = logging.getLogger("sim")

FLOAT_KEYS = {"rotation_time": (1.0, 60.0), "extend_time": (1.0, 60.0), "processing_time": (0.0, 600.0),
              "gripper_t_high": (0.05, 60.0), "gripper_t_low": (0.05, 60.0), "gripper_ad_low": (0.0, 30.0), "gripper_ad_high": (0.0, 30.0),
              "holder_t_high": (0.05, 60.0), "holder_t_low": (0.05, 60.0), "holder_ad_low": (0.0, 30.0), "holder_ad_high": (0.0, 30.0),
              "motor_start_delay": (0.0, 10.0), "motor_stop_delay": (0.0, 10.0), "anim_trigger": (0.005, 1.0), "bh01_hold_s": (0.0, 30.0), "bh02_hold_s": (0.0, 30.0), "store_clear_deg": (5.0, 80.0)}
INT_KEYS = {"ticks_per_item": (10, 200), "item_spacing_ticks": (0, 100)}
BOOL_KEYS = ("fsl11", "fsh01", "fsl01", "fh01", "fl01", "fsh02", "fsl02", "fh02", "fl02")


def _num(d: dict, key: str, default: float) -> float:
    try:
        v = float(d.get(key, default))
    except (TypeError, ValueError):
        return default
    return v if math.isfinite(v) else default


class Simulator:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        r = cfg["robot"]
        self.cell = RobotCell(Params(rotation_time=r["rotation_time_s"], extend_time=r["extend_time_s"],
                                     processing_time=r["processing_time_s"], bh01_hold_s=r.get("bh01_hold_s", r.get("pulse_hold_s", 0.3)),
                                     bh02_hold_s=r.get("bh02_hold_s", r.get("pulse_hold_s", 0.3)),
                                     store_clear_deg=r.get("store_clear_deg", 30.0)))
        self.server = SimServer(cfg)
        self.ui: UiLink | None = None
        self.cycle = cfg["sim"]["cycle_ms"] / 1000.0
        self.t = 0.0
        self.clients = 0
        self.cmd: dict = {}
        self.out: dict = {}
        self.udp = None
        vis = cfg["visual"]
        if vis.get("enabled", True):
            self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.udp_addr = (vis["host"], vis["port"])

    def apply_ui(self):
        u = self.ui.latest if self.ui else {}
        p = self.cell.p
        if u:
            for k, (lo, hi) in FLOAT_KEYS.items():
                setattr(p, k, min(hi, max(lo, _num(u, k, getattr(p, k)))))
            for k, (lo, hi) in INT_KEYS.items():
                setattr(p, k, int(min(hi, max(lo, _num(u, k, getattr(p, k))))))
            for k in BOOL_KEYS:
                setattr(p, k, bool(u.get(k, getattr(p, k))))
        if self.ui:
            if self.ui.take("reset_seq"):
                self.cell.reset()
                log.info("robot simulation reset")
            if self.ui.take("clear_transport_seq"):
                self.cell.clear_transport()

    def send_visual(self):
        if not self.udp:
            return
        c = self.cell
        p = c.p
        params = {k: getattr(p, k) for k in list(FLOAT_KEYS) + list(INT_KEYS) + list(BOOL_KEYS)}
        msg = {"t": round(self.t, 3), "state": c.state, "state_name": c.state_name, "t_state": round(c.t_state / 60.0, 4),
               "rot": c.rot.y, "ext": c.ext.y, "has_item": c.has_item, "gripper": c.gripper.pos, "holder": c.holder.pos,
               "motor": c.motor.pos, "items": [[s, pos, col] for s, pos, col in c.items()],
               "cmd": {k: (bool(v) if isinstance(v, bool) else int(v)) for k, v in self.cmd.items()}, "out": self.out,
               "plc": self.clients > 0, "clients": self.clients, "cycles": c.cycles, "delivered": c.item_count,
               "first_free": c.first_free, "params": params}
        try:
            self.udp.sendto(json.dumps(msg).encode(), self.udp_addr)
        except OSError:
            pass

    async def step_cycle(self):
        self.apply_ui()
        self.clients = self.server.client_count()
        # nobody connected: no commands (the robot stays at its ready position)
        self.cmd = await self.server.read_commands() if self.clients > 0 else {}
        self.out = self.cell.step(self.cycle, self.cmd)
        self.t += self.cycle
        await self.server.write_outputs(self.out)
        self.send_visual()

    async def run(self):
        await self.server.start()
        self.ui = await UiLink.start(self.cfg["visual"]["command_port"])
        next_t = time.monotonic()
        last_log = 0.0
        try:
            while True:
                await self.step_cycle()
                now = time.monotonic()
                if now - last_log > 2.0:
                    c = self.cell
                    log.info("t=%6.1fs state=%d (%s)  rot=%.1f ext=%.1f  XR=%d YR=%s  gripper %s holder %s motor %s  items=%d delivered=%d  clients=%d",
                             self.t, c.state, c.state_name, c.rot.y, c.ext.y, c.xr, self.cmd.get("YR", 0),
                             "H" if c.gripper.at_high else ("L" if c.gripper.at_low else "-"),
                             "H" if c.holder.at_high else ("L" if c.holder.at_low else "-"), "run" if c.motor.at_high else "off",
                             len(c.items()), c.item_count, self.clients)
                    last_log = now
                next_t += self.cycle
                delay = next_t - time.monotonic()
                if delay < -5 * self.cycle:
                    next_t, delay = time.monotonic(), 0
                await asyncio.sleep(max(0.0, delay))
        finally:
            await self.server.stop()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("-c", "--config", default=None)
    ap.add_argument("--endpoint", help="standalone mode: override opcua.endpoint")
    ap.add_argument("--publish-cap-ms", type=float, default=None)
    ap.add_argument("-v", "--verbose", action="store_true")
    a = ap.parse_args()
    logging.basicConfig(level=logging.DEBUG if a.verbose else logging.INFO,
                        format="%(asctime)s %(name)s %(levelname)s %(message)s")
    logging.getLogger("asyncua").setLevel(logging.INFO if a.verbose else logging.WARNING)
    cfg = cfgmod.load(a.config)
    if a.endpoint:
        cfg["opcua"]["endpoint"] = a.endpoint
    if a.publish_cap_ms is not None:
        cfg["opcua"]["publishing_interval_cap_ms"] = a.publish_cap_ms
    try:
        asyncio.run(Simulator(cfg).run())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
