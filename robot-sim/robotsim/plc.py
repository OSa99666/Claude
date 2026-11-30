"""A PLC program for the robot cell (used by the mock PLC and by the tests; the real PLC is your CODESYS program).

It reacts to what the robot asks for (R_XR): controls the **gripper** and the **holder**, runs the **transport motor**, and answers the robot
with its own states (R_YR).  Convention used here (the PLC decides, the simulation only reports the states):
gripper / holder  Low = open, High = closed (a closed holder keeps the item, the transport only carries it away once the holder is open).
"""
from __future__ import annotations

from .model import (CLEARED_STORE, CLOSE_GRIPPER, CLOSE_HOLDER, DONE, GO_TO_READY, GRIPPER_CLOSED, GRIPPER_OPEN, HOLDER_CLOSED,
                    HOLDER_OPEN, ITEM_READY, NO_INFORMATION, OPEN_GRIPPER, OPEN_HOLDER, READY_FOR_PROCESSING)


class CellPlc:
    def __init__(self, release_delay_s: float = 2.0):
        self.gripper_open = True            # the commanded state
        self.holder_open = True
        self.motor = True
        self.release_delay = release_delay_s
        self._t_done = 0.0
        self.yr = NO_INFORMATION
        self.items_started = 0

    def step(self, dt: float, inp: dict) -> dict:
        """inp: the PLC inputs by name without the R_ prefix (XGH11 ... XR, XG, BH01, BH02).  Returns the PLC outputs (YH11 ... YR, YG)."""
        xr = int(inp.get("XR", 0))
        yr = NO_INFORMATION
        if xr == READY_FOR_PROCESSING:
            yr = ITEM_READY                                   # a new item is always waiting in the store
        elif xr == OPEN_GRIPPER:
            self.gripper_open = True
            if inp.get("XGL01"):
                yr = GRIPPER_OPEN
        elif xr == CLOSE_GRIPPER:
            self.gripper_open = False
            if inp.get("XGH01"):
                yr = GRIPPER_CLOSED
        elif xr in (OPEN_HOLDER, CLEARED_STORE):
            self.holder_open = True
            if inp.get("XGL02"):
                yr = HOLDER_OPEN
        elif xr == CLOSE_HOLDER:
            self.holder_open = False
            if inp.get("XGH02"):
                yr = HOLDER_CLOSED
        elif xr == DONE:
            self._t_done += dt
            self.holder_open = True                           # release the processed item onto the transport
            if inp.get("XGL02") and self._t_done >= self.release_delay:
                yr = GO_TO_READY
        if xr != DONE:
            self._t_done = 0.0
        self.yr = yr
        return {"YH11": self.motor, "YH01": not self.gripper_open, "YL01": self.gripper_open,
                "YH02": not self.holder_open, "YL02": self.holder_open, "YR": yr, "YG": yr}
