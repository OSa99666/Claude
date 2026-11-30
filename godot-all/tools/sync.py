#!/usr/bin/env python3
"""Copy the seven simulations' Godot scenes (main.gd / main.tscn) into godot-all/sims/<id>/ and write sims/sims.json
(title + UDP ports).  The sources stay in <sim>-sim/godot/ (single source of truth); godot-all/sims/ is generated."""
import json
import re
import shutil
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "godot-all" / "sims"
SIMS = ["ballplate", "valve", "transport", "level", "intersection", "jacket", "robot"]

shutil.rmtree(OUT, ignore_errors=True)
OUT.mkdir(parents=True)
index = []
for sid in SIMS:
    src = ROOT / f"{sid}-sim" / "godot"
    dst = OUT / sid
    dst.mkdir()
    shutil.copy(src / "main.gd", dst / "main.gd")
    tscn = (src / "main.tscn").read_text().replace('"res://main.gd"', f'"res://sims/{sid}/main.gd"')
    (dst / "main.tscn").write_text(tscn)
    title = re.search(r'config/name="([^"]+)"', (src / "project.godot").read_text()).group(1)
    cfgfile = next((ROOT / f"{sid}-sim" / "config").glob("*.toml"))
    vis = tomllib.loads(cfgfile.read_text())["visual"]
    index.append({"id": sid, "title": title, "port": int(vis["port"]), "cmd_port": int(vis["command_port"])})
(OUT / "sims.json").write_text(json.dumps(index, indent=1))
print("synced %d simulations into %s" % (len(index), OUT))
