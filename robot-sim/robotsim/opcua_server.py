"""OPC UA IO of the robot cell (node id = tag name).  Naming as in the PLC: Y = PLC output (to the simulation), X = PLC input (from it).

PLC -> simulation   R_YH11 Bool  transport motor start               R_YH01 / R_YL01 Bool  gripper switch to High / Low
                    R_YH02 / R_YL02 Bool  holder switch to High / Low   R_YR Int16  PLC -> robot commands / states (the block's XR)
                    R_YG   Int16  PLC FSM state (the block's XG, shown only)
simulation -> PLC   R_XGH11 Bool  transport motor running            R_XGH01 / R_XGL01 Bool  gripper High / Low state
                    R_XGH02 / R_XGL02 Bool  holder High / Low state     R_BH01 Bool  robot has gripped the item
                    R_BH02 Bool  robot has cleared the item store       R_XR Int16  robot -> PLC commands / states (the block's YR)
                    R_XG   Int16  robot FSM state (the block's YG)

Default mode "hub": the tags live on the common OPC UA server (plc-hub).  Mode "standalone": own server.
"""
from __future__ import annotations

import logging

from asyncua import Server, ua

from . import subscription_tweaks

log = logging.getLogger("opcua")

FOLDER = "Robot"
B, I16 = ua.VariantType.Boolean, ua.VariantType.Int16
PLC_TO_SIM = {"R_YH11": ("Transport to High (motor start)", B), "R_YH01": ("Gripper switch to High", B),
              "R_YL01": ("Gripper switch to Low", B), "R_YH02": ("Holder switch to High", B), "R_YL02": ("Holder switch to Low", B),
              "R_YR": ("PLC to robot interface - commands/states", I16), "R_YG": ("PLC to robot interface - FSM state", I16)}
SIM_TO_PLC = {"R_XGH11": ("Transport High state (motor running)", B), "R_XGH01": ("Gripper High state", B),
              "R_XGL01": ("Gripper Low state", B), "R_XGH02": ("Holder High state", B), "R_XGL02": ("Holder Low state", B),
              "R_BH01": ("Robot has gripped the item", B), "R_BH02": ("Robot has gripped the item and rotated away from the store (pulse)", B),
              "R_XR": ("Robot to PLC interface - commands/states", I16), "R_XG": ("Robot to PLC interface - FSM state", I16)}
ALL = {**PLC_TO_SIM, **SIM_TO_PLC}


class _Users:
    def __init__(self, user, password):
        self.user, self.password = user, password

    def get_user(self, iserver, username=None, password=None, certificate=None):
        from asyncua.crypto.permission_rules import User, UserRole
        if username == self.user and password == self.password:
            return User(role=UserRole.Admin, name=username)
        return None


class SimServer:
    def __init__(self, cfg: dict):
        o = cfg["opcua"]
        self.endpoint = o["endpoint"]
        self.uri = o["namespace_uri"]
        self.mode = o.get("mode", "hub")                  # "hub": common OPC UA server (plc-hub), "standalone": own server
        self.hub_cfg = cfg.get("hub")
        self.link = None
        self.cap_ms = float(o.get("publishing_interval_cap_ms", 0) or 0)
        self._auth = (o.get("username"), o.get("password")) if o.get("username") else None
        self.server: Server | None = None
        self.nodes: dict[str, object] = {}
        self._last: dict[str, object] = {}

    async def start(self):
        if self.mode == "hub":
            from plchub.client import HubLink              # the tags live on the common hub; nodes are cached stand-ins
            self.link = HubLink("robot", self.hub_cfg)
            await self.link.start()
            self.nodes = self.link.nodes
            return
        subscription_tweaks.apply(self.cap_ms)
        s = Server(user_manager=_Users(*self._auth)) if self._auth else Server()
        await s.init()
        s.set_endpoint(self.endpoint)
        s.set_server_name("Robot cell simulator")
        idx = await s.register_namespace(self.uri)
        folder = await s.nodes.objects.add_folder(idx, FOLDER)
        for name, (desc, vt) in ALL.items():
            n = await folder.add_variable(ua.NodeId(name, idx), name, False if vt == B else 0, varianttype=vt)
            n.description = desc
            if name in PLC_TO_SIM:
                await n.set_writable()
            self.nodes[name] = n
        await s.start()
        self.server = s
        self.ns_index = idx
        log.info("OPC UA server on %s, namespace %d (%s)", self.endpoint, idx, self.uri)

    async def stop(self):
        if self.link:
            await self.link.stop()
            return
        if self.server:
            await self.server.stop()

    def client_count(self) -> int:
        if self.link:
            return 1 if self.link.plc_connected() else 0      # the hub knows whether a PLC is connected
        b = self.server.bserver if self.server else None
        return len(b.clients) if b else 0

    async def read_commands(self) -> dict:
        """PLC outputs by name without the R_ prefix."""
        return {name[2:]: await self.nodes[name].read_value() for name in PLC_TO_SIM}

    async def write_outputs(self, vals: dict):
        """vals by name without the R_ prefix; only changed values are written."""
        for short, val in vals.items():
            name = "R_" + short
            vt = ALL[name][1]
            val = bool(val) if vt == B else int(val)
            if self._last.get(name) != val:
                await self.nodes[name].write_value(ua.DataValue(ua.Variant(val, vt)))
                self._last[name] = val
