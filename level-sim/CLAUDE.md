# Project context: level process simulation (standalone, fourth simulation)

Same pattern as `../ballplate-sim`, `../valve-sim`, `../transport-sim` (read their CLAUDE.md for the shared findings: CODESYS
1000 ms publishing-interval issue / `publishing_interval_cap_ms`, run.sh + launcher pattern).  `subscription_tweaks.py`, `ui_link.py`,
`config.py` are COPIES (keep in sync).  Naming: OPC UA folder `Level`, server `Level simulator`.

- User request: a SISO control process of order >= 3, modelled on the existing CODESYS level simulation (HMI picture: valve, delay,
  system/random oscillations, 2nd-order system, accumulator with reinforcement, random consumption, random noise, H/L switches).
- IO as given by the user: `T_FCV10` Int (PLC->sim, %Qw258), `T_LT10` Int (sim->PLC, %Iw258), `T_LSH10`, `T_LSL10` Bool (sim->PLC,
  both written %I60.0 - probably 60.0/60.1).  Raw 0..32000 = 0..100 % (Int16 like ballplate).  Port 4843, UDP 9876/9877.
  The binary switches are for a first on/off controller exercise.
- Model `levelsim/process.py`: dead time -> optional actuator lag -> 2nd order -> accumulator (integrator); order 3 (4 with lag) + delay.
  Defaults chosen so a P controller goes unstable around Kp ~5 and PI 2/100 s settles.  CONFIRMED by the user:
  `T_LSH10`/`T_LSL10` are true when the level has REACHED the mark (LSL: level <= low mark); `lsl_inverted` flips LSL to "covered" (optional).
- Mock PLC (`levelsim/mock_plc.py`): `--mode onoff` (valve 60 % / 0 on the switches, limit cycle ~13..87 % with marks 20/80) or `--mode pi`.
- Godot (`godot/main.gd`): vessel, inlet/outlet pipes + valves, switch lamps, scope (level/valve/setpoint line), scrolling parameter panel,
  camera block identical to the other sims.  Written without running Godot; the user has checked the view and confirmed it.
- Tests: `python -m pytest -q` in `level-sim` (14 pass).  Never put passwords/tokens in the repo.
- Vessel is OPEN at the top (user request): level > 100 % spills (`spilled`, `q_over`, `overflowing` in `process.py`, state keys `q_over/spilled/overflow`); Godot shows a rim ring, wall stream, puddle, HUD line.  Elbow of the inlet pipe closed with a sphere.  Not run in Godot.
- `T_LSHH10` (sim->PLC): high-high level switch with its own mark (`h_hh`, config `h_highhigh`, default 95 %, same hysteresis rule, lamp + panel field + scope line in Godot).  It first meant 'overflow'; the user changed it to a level switch (overflow is still shown in HUD/3D and implies LSHH at 100 %).
- Valves (user request, dark blue water upstream of each disc like valve-sim): the pipe has a transparent glass window (0.56 m) around each butterfly valve like in valve-sim, so the disc is visible; disc radius 0.11 fits the 0.12 pipe.  Not run in Godot.
- Common OPC UA server (user decision): all five simulations use ONE hub (`../plc-hub`, port 4840, all tags in ns=2 `urn:plcdemo:simulation`) as OPC UA CLIENTS of it (`HubLink`); `[opcua] mode = "hub"` (default) or `"standalone"` (own server, used by this simulation's tests).  The first simulation starts the hub, it stops 30 s after the last one; a dead simulation's tags -> default + bad quality.  Mock PLCs use `plchub.config.plc_target(cfg)`.  Needs `../plc-hub` on PYTHONPATH (run.sh and pytest.ini do that).
- Godot (user request): the control panel is semi-transparent (`_style_panel()`).
- Godot window title: `<project name>  (PLC Controlled)` (`run.sh --no-mock`, or started directly) or `(Mock PLC)` (run.sh default), set with `DisplayServer.window_set_title` so Godot's own " (DEBUG)" suffix is gone (`--mode mock|plc` after `--`).  Not run in Godot - user checks.
- Window title is re-applied every 0.5 s by a Timer (Godot overwrote the one-time title with its own " (DEBUG)" title).  Not run in Godot - user checks.
- CONFIRMED by the user: the window title reads correctly with the re-applied title (PLC Controlled).
- Godot (user request): the control panel is tabbed (Process / Test signals / Switches + Manual valve / Actions + Scope), `_tab` helper as in jacket-sim.  Not run in Godot - user checks.
- Scene can be hosted by the one-window viewer `../godot-all` (copied by its tools/sync.py): `_set_window_title` returns if the node has meta "embedded"; `port` / `cmd_port` are set by the viewer before `_ready`.
- Godot: automatic UI scale (`_apply_ui_scale`): content scale factor = max(1, window height / 1080), canvas_items mode, so panel / HUD text grows on higher resolutions (3D unchanged).  Not run in Godot - user checks.
