# Project context: valve simulation (standalone)

Second standalone simulation, same pattern as `../ballplate-sim` (read its CLAUDE.md for the shared
findings, e.g. the CODESYS 1000 ms publishing-interval issue and `publishing_interval_cap_ms`).
Goal: a number of independent simulations, each with its own launcher, startable from the desktop.
The third one (conveyor sorting) is `../transport-sim`.

- `valvesim/valve.py` model after fbValveSimulator (source: user's OSaWareHvl library XML, uploaded in chat;
  `fbEucTwoStatesAni` itself was not included, so the behaviour is inferred from its parameters).
- OPC UA: 4 Bool vars V_YH/V_YL (PLC->sim), V_XGH/V_XGL (sim->PLC), port 4841, ns `urn:valvesim:simulation`.
  Ports differ from the table (4840, UDP 9870/9871); valve uses UDP 9872/9873.
- `valvesim/subscription_tweaks.py` is a COPY of the table's (simulations stay standalone); keep in sync if fixed.
- Godot scene (`godot/main.gd`): butterfly valve in a pipe; confirmed working by the user.  Disc and red lever bar turn
  together (same direction, bar parallel to the disc plane); animated flow particles whose speed follows sin(opening).
  Written without Godot in the dev container, so visual changes can only be checked by the user.
- Original user IO note: V_XGH/V_XGL were both written "%I20.0" and V_YH/V_YL "%Q20.0" (probably 20.0/20.1).
- Tests: `python -m pytest -q` in `valve-sim` (9 pass).  Never put passwords/tokens in the repo.
- Safeguard FSH/FSL = FORCE to that state (confirmed by how the transport library uses them: FSH21 'Force extend', FSL11 'Force stop').
- Not verified: the CODESYS side / real PLC link for this simulation; `fbEucTwoStatesAni` precedence of force-true vs force-false is assumed (false wins).
- The Valve class (`valvesim/valve.py`) is copied to `../transport-sim/transportsim/twostate.py`; keep both in sync.
- Colours (latest, per user): dimmed palette shared with transport-sim - water dark blue 0x000065, disc dark yellow
  0x656500, lever dark red 0x650000, metal (0.6,0.63,0.68), particles soft light blue.  Constants at the top of
  `godot/main.gd`.  Not run in Godot after this change (user checks visuals).
- Naming convention (user): OPC UA folder and server name follow the project (`Ballplate`/`Ballplate simulator`, `Valve`/`Valve simulator`, `Transport`/`Transport simulator`).
- Godot camera (all three, identical code block at the end of `godot/main.gd`): arrows pan, Shift+arrows orbit, +/- zoom, Home reset,
  middle-drag pan.  Keys are only used if they reach `_unhandled_input` (a focused UI field keeps them).  Not run in Godot yet - user checks.
- CODESYS: subscription time must match the DatasourcesTasks cycle (40 ms needs 10 ms) or the DSM falls back to 1000 ms (see ballplate-sim/CLAUDE.md).
- Four LEDs on the actuator (command row V_YH/V_YL, feedback row V_XGH/V_XGL; green = High, yellow = Low, metal when off) with Label3D
  captions.  GDScript gotcha: a `var` in a nested block must not reuse a name declared earlier in the enclosing function (e.g. `sm`).
  Not run in Godot - user checks.
- Common OPC UA server (user decision): all five simulations use ONE hub (`../plc-hub`, port 4840, all tags in ns=2 `urn:plcdemo:simulation`) as OPC UA CLIENTS of it (`HubLink`); `[opcua] mode = "hub"` (default) or `"standalone"` (own server, used by this simulation's tests).  The first simulation starts the hub, it stops 30 s after the last one; a dead simulation's tags -> default + bad quality.  Mock PLCs use `plchub.config.plc_target(cfg)`.  Needs `../plc-hub` on PYTHONPATH (run.sh and pytest.ini do that).
- Godot (user request): the control panel is semi-transparent (`_style_panel()`).
- Godot window title: `<project name>  (PLC Controlled)` (`run.sh --no-mock`, or started directly) or `(Mock PLC)` (run.sh default), set with `DisplayServer.window_set_title` so Godot's own " (DEBUG)" suffix is gone (`--mode mock|plc` after `--`).  Not run in Godot - user checks.
- Window title is re-applied every 0.5 s by a Timer (Godot overwrote the one-time title with its own " (DEBUG)" title).  Not run in Godot - user checks.
- CONFIRMED by the user: the window title reads correctly with the re-applied title (PLC Controlled).
- Scene can be hosted by the one-window viewer `../godot-all` (copied by its tools/sync.py): `_set_window_title` returns if the node has meta "embedded"; `port` / `cmd_port` are set by the viewer before `_ready`.
- Godot: automatic UI scale (`_apply_ui_scale`): content scale factor = max(1, window height / 1080), canvas_items mode, so panel / HUD text grows on higher resolutions (3D unchanged).  Not run in Godot - user checks.
