# Project context: intersection simulation (standalone, fifth simulation)

Same pattern as the other sims (`../level-sim` is the closest: Bool/Int IO, mock PLC, panel).  `subscription_tweaks.py`, `ui_link.py`,
`config.py` are COPIES (keep in sync).  Naming: OPC UA folder `Intersection`, server `Intersection simulator`, port 4844, UDP 9878/9879.

- User request: re-create the existing CODESYS intersection simulation (picture: 2 crossing roads, vehicles, pedestrian crossings, orange
  crosses = broken lamps, smiley + 'Intersection fault' = crash).  IO tags exactly as supplied (29 Bool, `I_Y*` PLC->sim, `I_X*` sim->PLC).
  The supplied %Q/%I addresses overlap; the sim does not depend on them (tag names); corrected proposal in the README.
- Model `intersectionsim/model.py` (pure Python, no OPC UA): IDM car following, stop line / yellow decision / pedestrian yield,
  runners, pedestrians with push button + request lamp, collisions -> latched `crash` (display only), scoreboard, faults (broken lamps, detectors, buttons).
  Dark head = red.  Mock PLC `FixedTime` (also used in tests) = two-phase fixed-time controller with ped requests.
- CONFIRMED by the user: pedestrian group 1 walks along direction 1 and crosses the direction-2 road (PL1 green with TL1 green);
  detectors XTD11 = W arm, XTD12 = E, XTD21 = N, XTD22 = S; detector/button faults do not set I_XF.
- CONFIRMED by the user: `I_XF` is just a binary input for any error in the traffic light HARDWARE -> model: true while any lamp is broken or the UI forces it (`hw_fault`); detector/button faults do not set it (ask if they should).  Collisions are not an IO.
- Godot (`godot/main.gd`): 3D scene (road, zebra crossings, signal poles with lamp emission, cars with rounded generated bodies (superellipsoid meshes: body, cabin, window band, wheels, lights) created per id, pedestrians as rounded people (capsule torso/limbs, head with hair, hands, shoes; swinging arms and legs, varied clothes and skin tones, lie down when hit), detector loops, tree avenues and pavement strips with kerb stones (open at the crosswalks, rounded 1 m corners at the crossing) along both roads, flat lamp lenses, pedestrian crossing signs (one per crosswalk) and yield signs on direction 1, signal poles 0.6 m from the road edge, pedestrian light poles beside the crosswalks), orbit camera block as in the other sims but with CAM_DIST_MAX 140 for the big scene, scrolling panel.  (Was a 2D top view first; replaced on request.)  Written without running Godot; the user has checked the view and confirmed it (later visual changes are checked by the user as well).
- Tests: `python -m pytest -q` in `intersection-sim` (15 pass).  Never put passwords/tokens in the repo.
- Rear-end collisions (same lane) are detected in `_check_collisions`: follower is clamped to the rear of the leader, both `crashed` (red in Godot), counts as a crash (latched like any collision, shown by red cars only).
- Common OPC UA server (user decision): all five simulations use ONE hub (`../plc-hub`, port 4840, all tags in ns=2 `urn:plcdemo:simulation`) as OPC UA CLIENTS of it (`HubLink`); `[opcua] mode = "hub"` (default) or `"standalone"` (own server, used by this simulation's tests).  The first simulation starts the hub, it stops 30 s after the last one; a dead simulation's tags -> default + bad quality.  Mock PLCs use `plchub.config.plc_target(cfg)`.  Needs `../plc-hub` on PYTHONPATH (run.sh and pytest.ini do that).
- Godot (user request): the control panel is semi-transparent (`_style_panel()`).
- Godot window title: `<project name>  (PLC Controlled)` (`run.sh --no-mock`, or started directly) or `(Mock PLC)` (run.sh default), set with `DisplayServer.window_set_title` so Godot's own " (DEBUG)" suffix is gone (`--mode mock|plc` after `--`).  Not run in Godot - user checks.
- Window title is re-applied every 0.5 s by a Timer (Godot overwrote the one-time title with its own " (DEBUG)" title).  Not run in Godot - user checks.
- CONFIRMED by the user: the window title reads correctly with the re-applied title (PLC Controlled).
- Godot (user request): the control panel is tabbed (Traffic / Hardware + Scoreboard / Lamps / Detectors + Buttons), `_tab` helper as in jacket-sim.  Not run in Godot - user checks.
- Scene can be hosted by the one-window viewer `../godot-all` (copied by its tools/sync.py): `_set_window_title` returns if the node has meta "embedded"; `port` / `cmd_port` are set by the viewer before `_ready`.
- CONFIRMED by the user: pedestrian access is controlled by the PLC.  I_XPD1/I_XPD2 = pedestrian push buttons (simulator -> PLC); I_YPD1A/I_YPD2A = the pedestrian yellow access lamp (PLC -> simulator).  This is how it was already implemented; only the tag descriptions (manifest, README, server docstring) were reworded.
- CONFIRMED by the user: the yellow access lamp is purely a light that mimics I_YPD1A / I_YPD2A; it no longer influences the pedestrians (they re-press every 10 s while waiting).
- CONFIRMED by the user: the pedestrian push button drives the yellow access lamp in parallel with I_YPD1A / I_YPD2A (lit for the 0.6 s of a press); otherwise the lamps are controlled only by the PLC.  Godot-only wiring (`on2 = cmd PDnA or btn`), no model change.  Not run in Godot - user checks.
- CONFIRMED by the user (supersedes the previous line): the yellow access lamp is lit ONLY when I_YPD1A / I_YPD2A is on; the push button does not light it (the parallel wiring is done in the PLC program, not in the simulation).
- CONFIRMED by the user: a button press must not light anything in the view: the push button box on the pole no longer turns orange when pressed (only the yellow lamp lights, by I_YPD1A / I_YPD2A).  Not run in Godot - user checks.
- Godot (user request): the pedestrian yellow access lamp now sits directly on top of the push button, same size (0.18 x 0.18 x 0.1 box at y 1.49) instead of the box on top of the pole.  Not run in Godot - user checks.
- Godot: automatic UI scale (`_apply_ui_scale`): content scale factor = max(1, window height / 1080), canvas_items mode, so panel / HUD text grows on higher resolutions (3D unchanged).  Not run in Godot - user checks.
