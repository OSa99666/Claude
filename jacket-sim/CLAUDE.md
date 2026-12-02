# Project context: jacketed water tank (MPC test plant, sixth simulation)

Same pattern as the other simulations (level-sim is the closest); joins the common OPC UA hub (`../plc-hub`, port 4840, ns=2) - see the
hub's CLAUDE.md.  OPC UA folder `JacketTank` (standalone), hub folder `Simulations/JacketTank`; UDP 9880/9881; standalone endpoint 4845.

- Source: user's CODESYS library XML `JacketWaterTank.xml` (`fbSsHeatedJacketTank` = state-space simulator template with a Kalman filter,
  `fbAiAoScaling`), uploaded in chat (not in the repo).  `fbMpcKalmanFilter`, `fcStateSpaceModel`, `fbSystemIoScaling` were NOT included.
  The user's MPC (in the PLC) uses this plant; "basically a CSTR-like jacketed tank that works fine as an MPC example".
- IO as given: `M_YR01` heater control value, `M_YR02` level control value (PLC -> sim), `M_XG01` temperature, `M_XG02` level (sim -> PLC), all Int16,
  raw 0..32767 ("max is 32767").  Their %QW260/%IW260 addresses overlap (both tags of a pair); proposal %QW260/261, %IW260/261 in the README.
- Model `jacketsim/model.py`: 4 states, A/B/C/D/limits/initial state/ranges exactly the block's defaults (row-major array initial values),
  stepped once per PTSDT (1 s); KF omitted (deterministic plant; assumption to confirm); y = C x_next; outputs hold between samples.
  Test aids: d1/d2, d2 pulse, manual override, noise/offset/freeze, dead time, heater limit, gain/speed mismatch, reset/set state, hold.
- Mock PLC: two PI loops (`Controller`, tuned kp 1.5/ti 15 s heater, kp 2/ti 12 s inflow), `--temp-sp/--level-sp/--steps`; NOT an MPC.
- Godot (`godot/main.gd`): 3D tank with jacket (shell colour = wall temp, coils glow with heater power, water colour = temperature), inlet/outlet
  pipes + valves, level scale, scope (5 min, UI-only setpoint lines), panel with three tabs (Plant / Manual, Measurement / Faults, State / Scope); camera block as the others (CAM_DIST_MAX 40).
  WRITTEN WITHOUT RUNNING GODOT - the user checks it.
- Tests: `python -m pytest -q` in `jacket-sim` (9 pass).  Never put passwords/tokens in the repo.
- Godot (user request): the control panel is semi-transparent (`_style_panel()`).
- CONFIRMED by the user: the model runs fine with a real PLC (MPC) and matches the CODESYS simulation (the earlier assumptions on Kalman filter / matrix order / y=C x_next are settled).
- Godot window title: `<project name>  (PLC Controlled)` (`run.sh --no-mock`, or started directly) or `(Mock PLC)` (run.sh default), set with `DisplayServer.window_set_title` so Godot's own " (DEBUG)" suffix is gone (`--mode mock|plc` after `--`).  Not run in Godot - user checks.
- Window title is re-applied every 0.5 s by a Timer (Godot overwrote the one-time title with its own " (DEBUG)" title).  Not run in Godot - user checks.
- CONFIRMED by the user: the window title reads correctly with the re-applied title (PLC Controlled).
- Scene can be hosted by the one-window viewer `../godot-all` (copied by its tools/sync.py): `_set_window_title` returns if the node has meta "embedded"; `port` / `cmd_port` are set by the viewer before `_ready`.
- Godot (user request): the level-disturbance outlet is now the CONSUMPTION pipe: smaller (SMALL_PIPE 0.6), butterfly only (no actuator housing, no lever), flow shown whenever the level > 0.01 m (15 % base + d2 drain), labelled "consumption (level disturbance d2)".  Not run in Godot - user checks.
- Two new outputs sim -> PLC (user request, used by the MPC for fast disturbance compensation): `M_XG01D` heater disturbance (raw 0..32767 = 0..100 %) and `M_XG02D` level disturbance (0..32767 = 0..1), Int16, `d_to_raw` in model.py: linear and SIGNED (a negative disturbance -> negative raw, saturates at Int16), the live value of every 10 ms cycle (not held per 1 s sample), incl. a running d2 pulse; shown in the HUD.  Manifest now 114 tags.  The PLC side must be updated (new tags in the Data Source Manager).
- Godot: automatic UI scale (`_apply_ui_scale`): content scale factor = max(1, window height / 1080), canvas_items mode, so panel / HUD text grows on higher resolutions (3D unchanged).  Not run in Godot - user checks.
