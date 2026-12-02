# Project context: transport / sorting simulation (standalone)

Third standalone simulation, same pattern as `../ballplate-sim` and `../valve-sim` (read their CLAUDE.md for the
shared findings: CODESYS 1000 ms publishing-interval issue and `publishing_interval_cap_ms`, run.sh/launcher pattern).

- Source: user's library XML (`fbTransportSimulator`, `tTransportSimulatorPef`), uploaded in chat (not in the repo).
  `fbEucTwoStates` itself was not included; `transportsim/twostate.py` is a COPY of valve-sim's `valve.py`
  (motors: start delay; ejectors: stroke + action delays; safeguards FSH/FSL = FORCE that state).  Keep in sync.
- OPC UA: 46 variables (see README / `transportsim/io.py`), port 4842, ns `urn:transportsim:simulation`;
  UDP 9874/9875.  Item id word T_XCQ is UInt32.  Only PLC IO is on OPC UA; feed/force/timing are Godot UI values.
- `transportsim/transport.py`: model.  Deliberate deviation: ejector barrier = queue (library's flag logic overlaps items).
- `transportsim/mock_plc.py`: sorter tracking item types from the detector queue; works at the default speeds
  (T1 raw 24000); dense traffic (items stacked 60 ticks apart) can confuse it - it is only a mock.
- Godot scene (`godot/main.gd`): confirmed working by the user (written without Godot in the dev container, so the
  user checks visual changes).  Decisions made with the user: motors are cylinders (T1 motor beside conveyor 1);
  item-in-front sensors hang above the ejection positions; the gate detector lamp takes the item colour (off for
  untreated type 5, which has no detector bit and runs to store 1 - intended); all detectors/motors show the metal
  colour (`METAL`) when off; ejector rod (round, cylinder) and housing are 0.5 m so the piston stays inside when extended; pusher plate (rounded corners, generated mesh `_rounded_plate_mesh`) has the rod's metal colour.
- Not verified: the real PLC link / CODESYS program for this simulation; `ejector_travel_to_end` assumed true.
- Tests: `python -m pytest -q` in `transport-sim` (18 pass).  Never put passwords/tokens in the repo.
- Motors: running colour = the type-2 item green (`_tc(2)`), metal when stopped.
- View (latest): hopper + ramp at the T1 start (visual-only mapping of the first item length), items tip into open bins at the
  belt ends (the sim sends `store_in` arrival counters + `colours`; Godot animates the fall), item/lamp colours come from the
  ARGB words in the state (`colours`, `T_XCQ`).  Written WITHOUT being run in Godot (download of a Godot binary into the dev
  container was blocked), so the user must check it.
- Naming convention (user): OPC UA folder and server name follow the project (`Ballplate`/`Ballplate simulator`, `Valve`/`Valve simulator`, `Transport`/`Transport simulator`).
- Godot camera (all three, identical code block at the end of `godot/main.gd`): arrows pan, Shift+arrows orbit, +/- zoom, Home reset,
  middle-drag pan.  Keys are only used if they reach `_unhandled_input` (a focused UI field keeps them).  Not run in Godot yet - user checks.
- CODESYS: subscription time must match the DatasourcesTasks cycle (40 ms needs 10 ms) or the DSM falls back to 1000 ms (see ballplate-sim/CLAUDE.md).
- LEDs (like the valve): per motor command + running LED sitting directly on top of the motor, per ejector 2x2 LEDs directly on the housing at its back end (commands row, feedbacks row), green = High, yellow = Low, metal = off;
  `_led_node/_led/_caption/_add_motor_leds/_add_ejector_leds` in `godot/main.gd`.  Not run in Godot - user checks.
- Test aids (user-requested): fixed item sequence / seed / feed rate (`Transport.feed`, `reseed`), scoreboard (`stats`, type k -> store k+1,
  type 5 -> store 1; `_to_store` counts), faults (`Transport.fault`: ejector jams, sensor dropouts, motor trips latched until the PLC drops T_YH1n;
  own RNG `frng`).  UI keys: feed_pattern(_on), feed_seed, feed_rate, f_*; one-shot seq keys restart_feed_seq, reset_stats_seq, tripN_seq,
  jamN_seq, drop_all_seq.  Mock PLC resets a tripped motor (drops T_YH1n for 0.3 s when a commanded motor is not running for > 1 s).
  Godot: LineEdit support in the panel, Faults tab, scoreboard + faults in the HUD.  Tests: 18 pass.  Godot part not run - user checks.
- Common OPC UA server (user decision): all five simulations use ONE hub (`../plc-hub`, port 4840, all tags in ns=2 `urn:plcdemo:simulation`) as OPC UA CLIENTS of it (`HubLink`); `[opcua] mode = "hub"` (default) or `"standalone"` (own server, used by this simulation's tests).  The first simulation starts the hub, it stops 30 s after the last one; a dead simulation's tags -> default + bad quality.  Mock PLCs use `plchub.config.plc_target(cfg)`.  Needs `../plc-hub` on PYTHONPATH (run.sh and pytest.ini do that).
- Godot (user request): all control panels are semi-transparent (`_style_panel()`, tab content area made empty) in every simulation; boxes are slightly rounded (`_rbox_mesh(size, r)`, radius BOX_R = 1.2 cm, items 2 cm, cached per size); the detector gate is smaller (0.025 m posts, 0.05 m lamp).  Not run in Godot - user checks.
- Motors (user request): rounded housing (lathe mesh `_rcyl_mesh`), cooling fins + ribbed fan cover at the non-drive end, flange + shaft at the drive end (`_add_motor`, returns the housing whose colour shows running/tripped). Not run in Godot.
- Motors lowered to belt-frame height (axis y=0, shaft tip enters the conveyor side frame); ejector housing ends rounded (`_rcyl_mesh`); item-in-front sensors same size as the gate detector (0.025 m arms, 0.05x0.04x0.05 head).  Not run in Godot.
- Godot window title: `<project name>  (PLC Controlled)` (`run.sh --no-mock`, or started directly) or `(Mock PLC)` (run.sh default), set with `DisplayServer.window_set_title` so Godot's own " (DEBUG)" suffix is gone (`--mode mock|plc` after `--`).  Not run in Godot - user checks.
- Window title is re-applied every 0.5 s by a Timer (Godot overwrote the one-time title with its own " (DEBUG)" title).  Not run in Godot - user checks.
- CONFIRMED by the user: the window title reads correctly with the re-applied title (PLC Controlled).
- Scene can be hosted by the one-window viewer `../godot-all` (copied by its tools/sync.py): `_set_window_title` returns if the node has meta "embedded"; `port` / `cmd_port` are set by the viewer before `_ready`.
- Godot (user request): the T1 side frame on the side-conveyor side is cut open (BELT_W wide) in front of every ejector: items are pushed onto T2..T5 without passing through metal.  Not run in Godot - user checks.
- Godot: automatic UI scale (`_apply_ui_scale`): content scale factor = max(1, window height / 1080), canvas_items mode, so panel / HUD text grows on higher resolutions (3D unchanged).  Not run in Godot - user checks.
