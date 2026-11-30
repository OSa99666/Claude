# Project context: plc-hub (common OPC UA server of all simulations)

User decisions (this session): ONE OPC UA server for all (seven) simulations - port 4840, all tags in the same namespace ns=2; simulations are
started separately and talk to it; the first simulation starts it and it runs until the last one has stopped; there is a single PLC
with ONE connection.  Dead simulation -> its tags default value + bad quality.  Stop delay configurable (`stop_delay_s`, default 30 s).
Shared hub package (not copied into each simulation).

- Design chosen after a prototype measurement (see README): hub = separate detached process (NOT inside the first simulation, whose exit
  would kill the PLC connection), simulations = OPC UA clients via `plchub.client.HubLink` with decoupled I/O task.
- `plchub/manifest.py` is the single tag list (112 tags, generated once from the simulations' own lists; test keeps them equal).
- Diagnostics in ns=3.  Bad-quality default values are stored directly in the address space (asyncua nulls bad values otherwise).
- Simulations: `[opcua] mode = "hub"|"standalone"`; each simulation's `opcua_server.py` has both paths (`HubNode` stand-ins make the
  existing read/write code work unchanged).  Mock PLCs: `plchub.config.plc_target(cfg)` + `plchub.mock_support.tolerate_bad_quality()`.
- run.sh of every simulation exports `PYTHONPATH=../plc-hub`; their pytest.ini has `pythonpath = . ../plc-hub`; their own tests run in
  standalone mode.
- Gotchas found: asyncua server does not keep the client's session name (patched to tell simulations from the PLC); mock PLCs crash on
  bad-quality reads (a real PLC just sees the quality); a PLC that is gone leaves the last PLC -> sim values in the hub (simulations only
  use them while a PLC client is connected).  CONFIRMED by the user on the real PLC: one CODESYS connection controls all simulations in parallel through the hub.
  Bad quality (dead simulation), CONFIRMED by the user: the PLC variables of the stopped simulation FREEZE at their last value (the default value
  is not applied by the Data Source Manager) and the Data Source Manager shows an indication that the data is not current - accepted by the user.
- Tests: `python -m pytest -q` in `plc-hub` (9 pass).  Never put passwords/tokens in the repo.
- All seven at once (user request): `../run-all.sh` (repo root) starts every sim's `run.sh --no-mock` (real PLC) 2 s apart, one log each in `../logs/run-all-<sim>.log`; `--tile` arranges the seven Godot windows in a 4 x 2 grid (Godot `--windowed --resolution --position` via the sims' `GODOT_ARGS` env var in run.sh), `--only a,b`, `--mock`, `--no-godot`.  `../install_desktop_launcher.sh [--tile]` makes one desktop shortcut for it.  Headless run verified here (hub + 7 sims up, Ctrl+C stops all); Godot windows/tiling not run - user checks.
- CONFIRMED by the user: ../run-all.sh works, also with --tile (all seven sims against the real PLC).
- One-window viewer (user request): `../godot-all` + `../run-all.sh --one-window` (optional; default is still seven windows, rollback tag `pre-one-window` = 790ba9e).  Not run in Godot - user checks.
