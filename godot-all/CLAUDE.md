# Project context: godot-all (one-window viewer, optional)

User request: one Godot window running all simulation views as tabs, with an option to roll back to the seven-window mode (kept as the default;
commit 790ba9e; the tag `pre-one-window` exists only locally, pushing tags was refused).  `main.gd` builds a TabContainer; per simulation a SubViewportContainer (stretch) + SubViewport
(own_world_3d) with `sims/<id>/main.tscn` instanced (copied by `tools/sync.py`; `sims/` is generated and git-ignored).  The viewer sets meta
"embedded" (scene must not set the window title) and the scene's `port` / `cmd_port` before `add_child`; `--mode mock|plc` after `--` is read by
the viewer (title) and by every scene (own argument parsing).  Only the visible tab gets input (`gui_disable_input`), the scenes' camera keys
only react to key presses that reached their own viewport.  `run-all.sh --one-window` runs the simulators headless (`--no-godot`) plus the viewer.
Written WITHOUT running Godot (headless Python side verified: sync + start/stop of seven sims) - the user checks the view.
- CONFIRMED by the user: the one-window viewer works fine in Godot.
- UI scale: `_update_scale` sets `size_2d_override` (+ stretch) of every SubViewport to size / max(1, height/1080) so panels and HUDs grow on windows higher than 1080 px (the scenes skip their own scaling when they have meta "embedded").  Not run in Godot - user checks.
- The tab headers of the TabContainer (root window, not content-scaled) get a font size of 16 x max(1, window height / 1080).  Not run in Godot - user checks.
