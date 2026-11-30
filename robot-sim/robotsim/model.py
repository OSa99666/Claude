"""Robot cell: a finite state machine that exchanges commands and states with the PLC (a port of the CODESYS block ``fbRobotSimulator``).

The robot is NOT controlled by the PLC.  The robot (this model) runs its own sequence and tells the PLC what it needs
(``XR`` = robot -> control: open/close gripper, open/close holder, cleared store, done ...); the PLC answers with its states
(``YR`` = control -> robot: item ready, gripper open/closed, holder open/closed, go to ready, control fault).  The PLC controls the
**gripper** (at the end of the arm), the **holder** (the fixture where the robot processes the device) and the **transport motor**
(carries the processed item away).  Names below are the PLC tag names without the ``R_`` prefix.

Cycle (one item):  ready -> pickup (extend, open gripper, close gripper) -> retract -> rotate 90 deg to the working position (open holder) ->
extend -> holder open -> holder closed (the item is now in the holder = first transport position) -> open gripper -> move to the processing
position -> process for ``processing_time`` -> done -> (PLC opens the holder, the transport carries the item away) -> go to ready -> return.

Differences to the CODESYS block (its library blocks fbSRamp / fbEucTwoStatesAni were not supplied):
* the rotation / extension ramps are modelled as a critically damped (S-shaped) second-order smoothing whose settling time (into the position
  dead band) equals the configured rotation / extension time; the block's quadratic command shaping is not needed with it;
* gripper, holder and motor use the same two-state model as the valve / transport simulations;
* BH01 (gripper closed at the pickup position) is a pulse on for ``bh01_hold_s`` (a PLC reading over OPC UA would otherwise miss a 10 ms pulse);
  BH02 is a pulse too: it starts when the robot has gripped the item and rotated away from the store by ``store_clear_deg`` and is held
  ``bh02_hold_s`` (also a pulse at a reset).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from .twostate import Valve, ValveParams

# robot FSM states (YG / R_XG)
READY, AT_PICKUP, PICKUP_GRIPPER_OPEN, PICKUP_GRIPPER_CLOSE, PICKUP_RETRACT, ROTATE_TO_WORKING, AT_WORKING_EXTEND, \
    WORK_HOLDER_OPEN, WORK_HOLDER_CLOSE, MOVE_TO_PROCESSING, PROCESSING, PROCESSING_DONE, RETURN_TO_READY, HALT = range(14)
STATE_NAMES = ["Ready position", "At pickup", "Pickup: gripper open", "Pickup: gripper close", "Pickup: retract arm",
               "Rotate to working position", "Working: extend arm", "Working: holder open", "Working: holder close",
               "Move to processing position", "Processing", "Processing done", "Return to ready position", "Halt"]

# robot -> control (R_XR; the block's YR)
NO_INFORMATION, READY_FOR_PROCESSING, OPEN_GRIPPER, CLOSE_GRIPPER, _4, CLEARED_STORE, OPEN_HOLDER, CLOSE_HOLDER, DONE = 0, 1, 2, 3, 4, 5, 6, 7, 8
# control -> robot (R_YR; the block's XR)
ITEM_READY, GRIPPER_OPEN, GRIPPER_CLOSED, HOLDER_OPEN, HOLDER_CLOSED, GO_TO_READY, CONTROL_FAULT = 1, 2, 3, 4, 5, 6, 7

MAX_ROT, MIN_ROT = 90.0, 0.0                     # deg
MAX_EXT, MIN_EXT, PROC_EXT = 100.0, 0.0, 45.0    # % of the arm extension
DEADBAND = 0.5
FIRST, LAST, OFFLOAD = 1, 10, 6                  # transport slots (1-based, like the block)
ITEM_COLOUR = 0xFF400080                         # ARGB of item 1 (purple); no item: 0xFFC0C0C0
NO_COLOUR = 0xFFC0C0C0
STATE_COLOUR_NAMES = {}


def _settle_factor(ratio: float) -> float:
    """x with (1 + x) * exp(-x) = ratio  (critically damped step response reaches 'ratio' of the remaining distance)."""
    lo, hi = 0.0, 40.0
    for _ in range(60):
        mid = (lo + hi) / 2
        if (1 + mid) * math.exp(-mid) > ratio:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


class Smooth:
    """S-shaped position profile: critically damped 2nd-order response; in position (|target - y| < deadband) after about ``settle`` seconds
    for a full-range move."""

    def __init__(self, full_range: float, settle: float, deadband: float = DEADBAND, y: float = 0.0):
        self.full_range, self.deadband = full_range, deadband
        self.y, self.v = y, 0.0
        self.set_time(settle)

    def set_time(self, settle: float):
        self.settle = max(1.0, settle)
        self.omega = _settle_factor(self.deadband / self.full_range) / self.settle

    def init(self, y: float):
        self.y, self.v = y, 0.0

    def step(self, dt: float, target: float):
        n = max(1, int(math.ceil(dt / 0.005)))
        h = dt / n
        w = self.omega
        for _ in range(n):
            a = w * w * (target - self.y) - 2 * w * self.v
            self.v += a * h
            self.y += self.v * h


@dataclass
class Params:
    rotation_time: float = 4.0            # s   PEF.lrRobotRotationTime (minimum 1 s)
    extend_time: float = 4.0              # s   PEF.lrRobotExtendTime
    processing_time: float = 10.0         # s   PEF.lrProcessingTime
    gripper_t_high: float = 1.5
    gripper_t_low: float = 1.5
    gripper_ad_low: float = 0.05
    gripper_ad_high: float = 0.05
    holder_t_high: float = 1.5
    holder_t_low: float = 1.5
    holder_ad_low: float = 0.05
    holder_ad_high: float = 0.05
    motor_start_delay: float = 0.1        # s   PEF.ltMotorStartDelay
    motor_stop_delay: float = 0.0
    anim_trigger: float = 0.03            # s   PEF.ltAnimationTriggerT1: one transport tick per this time while the motor runs
    ticks_per_item: int = 60              # PEF.iTicksPerItem: item size in ticks (1 tick = 1 cm)
    item_spacing_ticks: int = 10          # PEF.iItemSpacingTicks
    bh01_hold_s: float = 0.3              # s  BH01 stays on this long after the gripper has closed at the pickup position
    bh02_hold_s: float = 0.3              # s  BH02 stays on this long after the robot has rotated away from the pickup position (also at a reset)
    store_clear_deg: float = 30.0         # deg  BH02 / "cleared store": rotation margin away from the store with the item gripped
    # UI fault injection (the block's FSL11, FSH01, FSL01, FH01, FL01, FSH02, FSL02, FH02, FL02)
    fsl11: bool = False
    fsh01: bool = False
    fsl01: bool = False
    fh01: bool = False
    fl01: bool = False
    fsh02: bool = False
    fsl02: bool = False
    fh02: bool = False
    fl02: bool = False


@dataclass
class Item:
    iid: int = 0
    pos: int = 0
    colour: int = NO_COLOUR


class RobotCell:
    QUICK_STOP = 0.1

    def __init__(self, p: Params | None = None):
        self.p = p or Params()
        self.rot = Smooth(MAX_ROT - MIN_ROT, self.p.rotation_time)
        self.ext = Smooth(MAX_EXT - MIN_EXT, self.p.extend_time)
        self.motor = Valve(ValveParams(t_to_high=0.1, t_to_low=0.001, ad_from_low=0.0, ad_from_high=0.0))
        self.gripper = Valve(ValveParams())
        self.holder = Valve(ValveParams())
        self.transport = [Item() for _ in range(LAST + 1)]      # index 0 unused (1-based slots)
        self.state = READY
        self.saved_state = READY
        self.t_state = 0.0
        self.rot_cmd, self.ext_cmd = MIN_ROT, MIN_EXT
        self.has_item = False
        self.first_free = True
        self.anim_acc = 0.0
        self.t = 0.0
        self.xr = NO_INFORMATION              # robot -> control
        self.bh01 = self.bh02 = False
        self._bh01_left = self._bh02_left = 0.0
        self._bh02_latch = False
        self.item_count = 0                   # items delivered to the offload end
        self.cycles = 0
        self.first_cycle = True
        self.last_cmd: dict = {}
        self._reset(initial=True)

    # ------------------------------------------------------------------ helpers
    def _apply_params(self):
        p = self.p
        self.rot.set_time(p.rotation_time)
        self.ext.set_time(p.extend_time)
        m, g, h = self.motor.p, self.gripper.p, self.holder.p
        m.t_to_high, m.t_to_low = max(p.motor_start_delay, 1e-3), max(p.motor_stop_delay, 1e-3)
        m.safeguard_low = p.fsl11
        g.t_to_high, g.t_to_low, g.ad_from_low, g.ad_from_high = p.gripper_t_high, p.gripper_t_low, p.gripper_ad_low, p.gripper_ad_high
        g.safeguard_high, g.safeguard_low, g.force_true, g.force_false = p.fsh01, p.fsl01, p.fh01, p.fl01
        h.t_to_high, h.t_to_low, h.ad_from_low, h.ad_from_high = p.holder_t_high, p.holder_t_low, p.holder_ad_low, p.holder_ad_high
        h.safeguard_high, h.safeguard_low, h.force_true, h.force_false = p.fsh02, p.fsl02, p.fh02, p.fl02

    def _reset(self, initial=False):
        self.state = READY
        self.t_state = 0.0
        self.rot_cmd, self.ext_cmd = MIN_ROT, MIN_EXT
        self.rot.init(MIN_ROT)
        self.ext.init(MIN_EXT)
        self.has_item = False
        self.gripper.set_position(False)
        self.holder.set_position(False)
        for i in range(FIRST, LAST + 1):
            self.transport[i] = Item()
        self.first_free = True
        self.bh02_reset = True

    def reset(self):
        """RX: reset the robot simulation (robot to ready, gripper / holder low, transport emptied)."""
        self._reset()

    def clear_transport(self):
        """RX01: empty the transport."""
        for i in range(FIRST, LAST + 1):
            self.transport[i] = Item()

    def _ok(self, ext_target: float, rot_target: float) -> tuple[bool, bool]:
        return (abs(ext_target - self.ext.y) < DEADBAND, abs(rot_target - self.rot.y) < DEADBAND)

    def _go(self, state: int):
        self.state = state
        self.t_state = 0.0

    def _shift_down(self):
        for i in range(LAST, FIRST, -1):
            self.transport[i] = self.transport[i - 1]

    # --------------------------------------------------------------------- step
    def step(self, dt: float, cmd: dict) -> dict:
        """cmd: PLC outputs by name without the R_ prefix (YH11, YH01, YL01, YH02, YL02, YR, YG).  Returns the PLC inputs."""
        p = self.p
        self._apply_params()
        self.last_cmd = cmd
        xr = int(cmd.get("YR", 0))                         # the block's XR: control -> robot
        self.t += dt
        self.t_state += dt
        tb_bh01 = tb_bh02 = False
        tb_enter = False
        yr_out = NO_INFORMATION                             # the block's tiYr (robot -> control)
        reset_now = False
        if self.bh02_reset:
            reset_now = True
            self._bh02_latch = False
            self.bh02_reset = False
        T_pet = max(p.extend_time, 1.0) / (2 * math.pi)     # kept for reference of the block's command shaping (not needed here)

        # control fault: quick stop and halt
        if xr == CONTROL_FAULT and self.state != HALT:
            self.ext_cmd = self.ext.y + self.QUICK_STOP * (self.ext_cmd - self.ext.y)
            self.rot_cmd = self.rot.y + self.QUICK_STOP * (self.rot_cmd - self.rot.y)
            self.saved_state = self.state
            self._go(HALT)

        s = self.state
        if s == READY:
            yr_out = READY_FOR_PROCESSING
            self.ext_cmd, self.rot_cmd = MIN_EXT, MIN_ROT
            eok, rok = self._ok(MIN_EXT, MIN_ROT)
            if xr == ITEM_READY and eok and rok and self.first_free:
                self._go(AT_PICKUP)
        elif s == AT_PICKUP:
            self._bh02_latch = False                        # the next pickup starts: arm the BH02 pulse again
            yr_out = OPEN_GRIPPER
            self.ext_cmd, self.rot_cmd = MAX_EXT, MIN_ROT
            eok, rok = self._ok(MAX_EXT, MIN_ROT)
            if eok and rok:
                self._go(PICKUP_GRIPPER_OPEN)
        elif s == PICKUP_GRIPPER_OPEN:
            yr_out = OPEN_GRIPPER
            self.ext_cmd, self.rot_cmd = MAX_EXT, MIN_ROT
            if xr == GRIPPER_OPEN:
                self._go(PICKUP_GRIPPER_CLOSE)
        elif s == PICKUP_GRIPPER_CLOSE:
            yr_out = CLOSE_GRIPPER
            self.ext_cmd, self.rot_cmd = MAX_EXT, MIN_ROT
            if xr == GRIPPER_CLOSED:
                tb_bh01 = True
                self.has_item = True
                self._go(PICKUP_RETRACT)
        elif s == PICKUP_RETRACT:
            self.rot_cmd = MIN_ROT
            self.ext_cmd = MIN_EXT
            eok, rok = self._ok(MIN_EXT, MIN_ROT)
            if eok and rok:
                self._go(ROTATE_TO_WORKING)
        elif s == ROTATE_TO_WORKING:
            yr_out = OPEN_HOLDER
            if self.has_item and self.rot.y >= p.store_clear_deg:
                if not self._bh02_latch:                    # once per cycle (until the next pickup starts)
                    tb_bh02 = True
                self._bh02_latch = True
                yr_out = CLEARED_STORE
            self.ext_cmd = MIN_EXT
            self.rot_cmd = MAX_ROT
            eok, rok = self._ok(MIN_EXT, MAX_ROT)
            if eok and rok:
                self._go(AT_WORKING_EXTEND)
        elif s == AT_WORKING_EXTEND:
            self.rot_cmd = MAX_ROT
            self.ext_cmd = MAX_EXT
            eok, rok = self._ok(MAX_EXT, MAX_ROT)
            if eok and rok:
                self._go(WORK_HOLDER_OPEN)
        elif s == WORK_HOLDER_OPEN:
            yr_out = OPEN_HOLDER
            self.ext_cmd, self.rot_cmd = MAX_EXT, MAX_ROT
            if xr == HOLDER_OPEN:
                self._go(WORK_HOLDER_CLOSE)
        elif s == WORK_HOLDER_CLOSE:
            yr_out = CLOSE_HOLDER
            self.ext_cmd, self.rot_cmd = MAX_EXT, MAX_ROT
            if xr == HOLDER_CLOSED:
                tb_enter = True
                self.has_item = False
                self._go(MOVE_TO_PROCESSING)
        elif s == MOVE_TO_PROCESSING:
            yr_out = OPEN_GRIPPER
            self.ext_cmd, self.rot_cmd = MAX_EXT, MAX_ROT
            eok = rok = False
            if xr == GRIPPER_OPEN:
                self.ext_cmd, self.rot_cmd = PROC_EXT, MAX_ROT
                eok, rok = self._ok(PROC_EXT, MAX_ROT)
            if xr == GRIPPER_OPEN and eok and rok:
                self._go(PROCESSING)
        elif s == PROCESSING:
            self.ext_cmd, self.rot_cmd = PROC_EXT, MAX_ROT
            if self.t_state >= p.processing_time:
                self._go(PROCESSING_DONE)
        elif s == PROCESSING_DONE:
            yr_out = DONE
            self.ext_cmd, self.rot_cmd = PROC_EXT, MAX_ROT
            if xr == GO_TO_READY:
                self._go(RETURN_TO_READY)
        elif s == RETURN_TO_READY:
            self.ext_cmd, self.rot_cmd = MIN_EXT, MIN_ROT
            eok, rok = self._ok(MIN_EXT, MIN_ROT)
            if eok and rok:
                self.cycles += 1
                self._go(READY)
        elif s == HALT:
            if xr != CONTROL_FAULT:
                self.state = self.saved_state
                self.t_state = 0.0

        # transport motor, item queue and animation
        self.motor.step(dt, bool(cmd.get("YH11", False)), not bool(cmd.get("YH11", False)))
        motor_high = self.motor.at_high
        if reset_now:
            self.clear_transport()
        if not motor_high:
            self.anim_acc = 0.0
        else:
            self.anim_acc += dt
        tick = False
        if self.anim_acc > p.anim_trigger and motor_high:
            tick = True
            self.anim_acc = 0.0
        if tb_enter:
            self._shift_down()
            self.transport[FIRST] = Item(1, 0, ITEM_COLOUR)
        max_pos = p.ticks_per_item * OFFLOAD
        if tick:
            first = self.transport[FIRST]
            if self.holder.at_low and first.iid > 0:                # the holder holds the item until it is open (low)
                first.pos += 1
                if first.pos > p.ticks_per_item + p.item_spacing_ticks:
                    self._shift_down()
                    self.transport[FIRST] = Item()
                if self.transport[FIRST].pos > max_pos:
                    self.transport[FIRST] = Item()
            for i in range(FIRST + 1, LAST + 1):
                it = self.transport[i]
                if it.iid > 0:
                    it.pos += 1
                    if it.pos > max_pos:
                        self.transport[i] = Item()
                        self.item_count += 1
        self.first_free = self.transport[FIRST].iid == 0

        # gripper, holder, ramps
        self.gripper.step(dt, bool(cmd.get("YH01", False)), bool(cmd.get("YL01", False)))
        self.holder.step(dt, bool(cmd.get("YH02", False)), bool(cmd.get("YL02", False)))
        self.rot.step(dt, self.rot_cmd)
        self.ext.step(dt, self.ext_cmd)

        # outputs; the one-cycle pulses are stretched
        if tb_bh01:
            self._bh01_left = p.bh01_hold_s
        if tb_bh02 or reset_now:
            self._bh02_left = p.bh02_hold_s
        self.bh01 = self._bh01_left > 0
        self.bh02 = self._bh02_left > 0
        self._bh01_left = max(0.0, self._bh01_left - dt)
        self._bh02_left = max(0.0, self._bh02_left - dt)
        self.xr = yr_out
        gh, gl = self.gripper.feedbacks()
        hh, hl = self.holder.feedbacks()
        return {"XGH11": motor_high, "XGH01": gh, "XGL01": gl, "XGH02": hh, "XGL02": hl, "BH01": self.bh01, "BH02": self.bh02,
                "XR": self.xr, "XG": self.state}

    # ------------------------------------------------------------- information
    @property
    def state_name(self) -> str:
        return STATE_NAMES[self.state]

    def items(self) -> list[tuple[int, int, int]]:
        """(slot, position in ticks, colour) of every item on the transport."""
        return [(i, it.pos, it.colour) for i, it in enumerate(self.transport) if i >= FIRST and it.iid > 0]
