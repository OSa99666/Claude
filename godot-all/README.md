# godot-all - all seven simulation views in one window

One Godot window with a tab per simulation (Ball on plate, Valve, Transport, Level, Intersection, Jacket tank, Robot cell).
Each tab is a `SubViewport` with its own 3D world that hosts the simulation's own scene; the simulators are the same separate
Python processes as before (UDP to the view, OPC UA through the common hub), so nothing changes for the PLC.

    ./run-all.sh --one-window            # real PLC: seven headless simulators + this viewer
    ./run-all.sh --one-window --mock     # demo with the mock PLCs
    ./install_desktop_launcher.sh --one-window     # desktop shortcut for it

`tools/sync.py` (run by `run-all.sh --one-window`) copies every `<sim>-sim/godot/main.gd|main.tscn` into `sims/<id>/` (generated, not
committed) and writes `sims/sims.json` (title, UDP ports from each sim's config).  The sources stay in the simulation folders.

## Rollback

The seven-window mode is unchanged and still the default: `./run-all.sh` (or each sim's own `run.sh`).  Commit of the state before the one-window viewer
was added: `790ba9e` (`git checkout 790ba9e`; a local tag `pre-one-window` points to it, but tags could not be pushed from the cloud session).  The only change in the simulations' scenes is a guard in `_set_window_title`
(returns if the node has the meta "embedded").
