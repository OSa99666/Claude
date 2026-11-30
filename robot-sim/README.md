# Robot cell simulation - PLC control demo

A robot cell, simulated in Python and shown in Godot (3D).  **The robot is not controlled by the PLC**: it runs its own sequence and the two sides
exchange commands and states through the IO (`R_XR` robot → PLC, `R_YR` PLC → robot).  The **PLC controls the gripper** at the end of the arm, the
**holder** (the fixture where the robot processes the device) and the **transport** that carries the processed item away.  It is a Python port of
the library block `fbRobotSimulator` (finite state machine).  Like the other simulations it joins the common OPC UA server of `../plc-hub`
(port 4840, ns=2).

```
 PLC (OPC UA client)             Linux PC
┌──────────────────┐  OPC UA   ┌─────────────────────────┐  UDP 9882 state   ┌──────────────────────┐
│ CODESYS          │──────────►│ Python simulator        │──────────────────►│ Godot: 3D view,      │
│ Data Source Mgr  │ port 4840 │ robot FSM, hub client   │◄──────────────────│ parameters, forces   │
└──────────────────┘           └─────────────────────────┘  UDP 9883 UI      └──────────────────────┘
```

## IO (OPC UA, namespace `urn:plcdemo:simulation` = ns=2 on the common hub, folder `Simulations/Robot`, string node ids)

Naming as in the PLC: `Y` = PLC output (to the simulation), `X` = PLC input (from it).

| Tag | Type | Direction | Meaning |
|---|---|---|---|
| `R_YH11` | Bool | PLC → sim | transport motor start (High) |
| `R_YH01`, `R_YL01` | Bool | PLC → sim | gripper switch to High / Low |
| `R_YH02`, `R_YL02` | Bool | PLC → sim | holder switch to High / Low |
| `R_YR` | Int16 | PLC → sim | PLC → robot commands/states (the block's `XR`), see below |
| `R_YG` | Int16 | PLC → sim | PLC FSM state (the block's `XG`; shown in Godot only) |
| `R_XGH11` | Bool | sim → PLC | transport motor running (after the start delay) |
| `R_XGH01`, `R_XGL01` | Bool | sim → PLC | gripper High / Low state (both false while it travels) |
| `R_XGH02`, `R_XGL02` | Bool | sim → PLC | holder High / Low state |
| `R_BH01` | Bool | sim → PLC | robot has gripped the item (pulse, held 0.3 s) |
| `R_BH02` | Bool | sim → PLC | robot has gripped the item and rotated away from the store by a margin (`store_clear_deg`, default 30°): level, held until the next pickup starts; plus a short pulse at a reset |
| `R_XR` | Int16 | sim → PLC | robot → PLC commands/states (the block's `YR`), see below |
| `R_XG` | Int16 | sim → PLC | robot FSM state (the block's `YG`) 0..13 |

**`R_XR` (robot → PLC):** 0 no information, 1 robot ready for processing, 2 open gripper, 3 close gripper, 5 robot is clear of the item store,
6 open holder, 7 close holder, 8 processing done.
**`R_YR` (PLC → robot):** 0 no information, 1 item ready (in the store), 2 gripper open, 3 gripper closed, 4 holder open, 5 holder closed,
6 robot free to go to ready position, 7 control fault (robot halts, resumes when `R_YR` is no longer 7).
**`R_XG` (robot state):** 0 ready position, 1 at pickup, 2 pickup gripper open, 3 pickup gripper close, 4 pickup retract arm, 5 rotate to working
position, 6 working extend arm, 7 working holder open, 8 working holder close, 9 move to processing position, 10 processing, 11 processing done,
12 return to ready position, 13 halt.

Notes on the tag list supplied: all `%Q`/`%I` addresses overlap (`%Q40.0`, `%I40.0`, `%QW262`, `%IW262`); the simulation identifies the tags by name
(proposal for the PLC: `R_YH11`..`R_YL02` = `%Q40.0`..`%Q40.4`, `R_YR` `%QW262`, `R_YG` `%QW263`; `R_XGH11`..`R_XGL02` + `R_BH01`/`R_BH02` =
`%I40.0`..`%I40.6`, `R_XR` `%IW262`, `R_XG` `%IW263`).  `R_BH01`/`R_BH02` were listed with the `%Q` outputs, but in the block they are outputs
of the robot (sim → PLC), and `R_BH02` is "robot has cleared store" in the ST (listed as "Robot Ready").

## The sequence (as in the CODESYS block)

`0 ready` (asks for an item: R_XR = 1; the PLC answers R_YR = 1 when an item is ready and the first transport position is free) → `1 at pickup`
(arm extends to the store, asks for the gripper to open) → `2` PLC opens the gripper (R_YR = 2) → `3` robot asks to close it; PLC closes it
(R_YR = 3), **BH01** → `4` arm retracts → `5` rotates 90° towards the holder (asks to open the holder, then reports "cleared store" = **BH02**, a level that stays on until the next pickup starts) →
`6` arm extends to the holder → `7` holder open (R_YR = 4) → `8` robot asks to close the holder, PLC closes it (R_YR = 5): **the item is now in the
holder = first transport position** → `9` robot asks to open the gripper (R_YR = 2) and moves to the processing position → `10` processing for
`processing_time` (10 s) → `11` done (R_XR = 8): the PLC opens the holder, which releases the item onto the transport, and sends R_YR = 6 →
`12` robot returns to ready.  **The item only moves while the holder is open (Low) and the transport motor runs** (one tick per 30 ms), through
the 6 slots to the green bin.  Convention in the mock PLC: gripper/holder Low = open, High = closed.

## Model (`robotsim/model.py`)

* FSM states, commands, thresholds (30° / 40° store window, 45 % processing extension, dead band 0.5, quick-stop factor 0.1), the transport queue
  (10 slots, 60 ticks per item + 10 spacing, 1 tick per `anim_trigger` while the motor runs, items removed after 6 item lengths) and the
  gating "next pickup only when the first position is free" are ported from the ST.
* **Not supplied / differences:** `fbSRamp` (rotation / extension ramps) and `fbEucTwoStatesAni` (gripper, holder, motor).  The ramps are modelled
  as an S-shaped critically damped smoothing that is *in position after the configured rotation / extension time* (4 s); gripper, holder and motor
  use the same two-state model as the valve / transport simulations (force/safeguard precedence as there).  BH01 is a pulse stretched to
  `pulse_hold_s` (0.3 s) so a PLC reading over OPC UA does not miss it; BH02 is a level (on from `store_clear_deg` of rotation with the item gripped
  until the next pickup starts).  With no PLC the robot waits at the ready position.
* Parameters (Godot panel = `tRobotSimulatorPef`): rotation / extension / processing time, gripper and holder delays, motor delays, animation
  trigger, ticks per item, item spacing; forces/safeguards FSL11, FSH01.., FSH02..; buttons *Reset simulation* (RX) and *Clear transport* (RX01).
  The item store itself (the mimic's *Enter item* / *Clear store* buttons) is part of the PLC program, the view shows the item at the store while the
  PLC reports "item ready".

## Quick start

```bash
./run.sh                 # simulator + mock PLC (the PLC side of the cell) + Godot; creates .venv on first run
./run.sh --no-mock       # the real PLC connects to opc.tcp://<this-pc>:4840 (the common hub)
./run.sh --no-godot      # headless
tools/install_desktop_launcher.sh      # desktop / app-menu icon (extra arguments go to run.sh)
pytest                                  # 11 tests incl. a real OPC UA round trip
```
`[opcua] mode = "standalone"` gives the simulation its own server (tests).  See `../plc-hub/README.md` for the common OPC UA server.

## Status

* Verified here: model tests (S-ramp timing, full state sequence, processing time, hold-until-open, first-position gating, pulses, control fault
  halt / resume, reset), the mock PLC program delivering items through the whole cell, OPC UA round trip, headless `run.sh` with the mock PLC,
  seven real simulations on the hub.
* **Not run in Godot** (no Godot in the development container) - the 3D view, the item / holder / gripper animation and the panel have to be checked by the user.
* Not verified: the real PLC program against the robot, and the timing of the robot movements against your mimic.
