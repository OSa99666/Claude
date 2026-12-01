#!/usr/bin/env python3
"""Builds docs/index.html (installation, running, adjustment options) from the repository itself:
tag tables from plc-hub/plchub/manifest.py, panel controls from each sim's godot/main.gd, defaults from each sim's config/*.toml.
Run:  python3 docs/tools/build_docs.py"""
import html
import re
import sys
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "plc-hub"))
from plchub.manifest import MANIFEST  # noqa: E402

E = html.escape

SIMS = [
    ("ballplate", "Ball on a tilting table", "Rolling ball on a 2 m x 2 m tilting plate; the PLC controls the two tilt angles (cascade of position / velocity / acceleration feedbacks).",
     "Int16 words, +-32000 raw", "PD / cascade control, 2-axis, fast loops (10 ms)"),
    ("valve", "Bistable valve", "Double-solenoid valve with transit times and action delays, safeguards and forced feedbacks.",
     "4 Bool", "Sequencing, supervision of two-state actuators"),
    ("transport", "Transport and sorting", "Main conveyor with a detector and four ejectors onto four side conveyors with stores; item types 1-5.",
     "46 tags (Bool, Int16, UInt32 item id)", "Sorting / tracking, motors and ejectors"),
    ("level", "Level process", "Open-top vessel: valve with dead time, 2nd-order block and accumulator (order 3), level switches LSL / LSH / LSHH.",
     "Int16 valve + level, 3 level switches", "On/off then PI control of a SISO process of order >= 3"),
    ("intersection", "Traffic intersection", "Two crossing roads with vehicles, pedestrians, push buttons, detectors, lamp feedback and collisions.",
     "29 Bool", "Sequential control of traffic lights"),
    ("jacket", "Jacketed tank (MPC)", "Heated tank with a jacket, level and temperature (MIMO state-space model, sample time 1 s).",
     "4 Int16, 0..32767", "Model predictive control with two inputs / two outputs"),
    ("robot", "Robot cell", "6-axis robot, store, work position with holder, conveyor with motor and a bin; the robot and the PLC exchange commands / states.",
     "16 tags (Bool, Int16)", "Handshake between a robot and a PLC, gripper / holder / motor control"),
]
MOCK = {
    "ballplate": ("PD controller holding the ball at the centre", "--pattern center|circle|square"),
    "valve": ("opens and closes the valve", "--hold <s> (wait at each end), --once"),
    "transport": ("sorts item types 1-4 onto T2..T5", "--speed <0..32767> (raw conveyor speed)"),
    "level": ("on/off controller on the level switches, or PI controller", "--mode onoff|pi, --setpoint <%> (pi), --open-pct <%> (onoff)"),
    "intersection": ("fixed-time two-phase signals with pedestrian requests", "--green <s> (green time per direction)"),
    "jacket": ("two PI loops: temperature -> heater, level -> inflow", "--temp-sp <degC>, --level-sp <m>, --steps <s> (toggle the setpoints)"),
    "robot": ("PLC side of the cell (gripper, holder, transport motor)", "-"),
}


# ------------------------------------------------------------ parsing helpers
def parse_panel(sid: str):
    """[(tab, [(heading, [control, ...]), ...]), ...] from the sim's _build_panel()."""
    src = (ROOT / f"{sid}-sim" / "godot" / "main.gd").read_text()
    a = src.index("func _build_panel")
    b = src.find("\nfunc ", a + 30)
    seg = src[a:b]
    tabs: list = []
    cur_tab = None
    cur_head = None

    def tab(name):
        nonlocal cur_tab, cur_head
        cur_tab = (name, [])
        tabs.append(cur_tab)
        cur_head = None

    def add(ctrl):
        nonlocal cur_head
        if cur_tab is None:
            tab("Panel")
        if cur_head is None:
            cur_head = ("", [])
            cur_tab[1].append(cur_head)
        cur_head[1].append(ctrl)

    def clean(t):
        t = t.replace("%s", "‹name›").replace("%d", "‹n›")
        return re.sub(r"\s+", " ", t).strip()

    s = r'"((?:[^"\\]|\\.)*)"'
    num = r"(-?[0-9.]+)"
    for line in seg.split("\n"):
        t = line.strip()
        m = re.search(r'_tab\(tabs,\s*' + s + r"\)", t)
        if m:
            tab(m.group(1))
            continue
        m = re.match(r"_heading\(\w+,\s*" + s, t)
        if m:
            if cur_tab is None:
                tab("Panel")
            cur_head = (clean(m.group(1)), [])
            cur_tab[1].append(cur_head)
            continue
        m = re.match(r"_spin\(\w+,\s*" + s + r",\s*" + num + r",\s*" + num + r",\s*" + num + r",\s*" + s, t)
        if m:
            add(("spin", clean(m.group(1)), f"{m.group(2)} .. {m.group(3)}", m.group(4)))
            continue
        m = re.match(r"_check\(\w+,\s*" + s, t)
        if m:
            add(("check", clean(m.group(1)), "", ""))
            continue
        m = re.match(r"_array_checks\(\w+,\s*" + s + r",\s*" + s + r",\s*(\d+)", t)
        if m:
            add(("check", clean(m.group(1)) + f" - one checkbox per unit ({m.group(3)})", "", ""))
            continue
        m = re.match(r"_line\(\w+,\s*" + s, t)
        if m:
            add(("text", clean(m.group(1)), "", ""))
            continue
        m = re.match(r"_button\(\w+,\s*" + s, t)
        if m:
            add(("button", clean(m.group(1)), "", ""))
            continue
        m = re.match(r"b\d\.text = " + s, t)
        if m:
            add(("button", clean(m.group(1)), "", ""))
    return tabs


def panel_html(sid):
    out = []
    for name, heads in parse_panel(sid):
        out.append(f'<h4>Tab “{E(name)}”</h4>')
        for head, ctrls in heads:
            if head:
                out.append(f"<h5>{E(head)}</h5>")
            rows = []
            for kind, label, rng, step in ctrls:
                if kind == "spin":
                    rows.append(f"<tr><td>{E(label)}</td><td>number</td><td>{E(rng)}</td><td>{E(step)}</td></tr>")
                elif kind == "check":
                    rows.append(f"<tr><td>{E(label)}</td><td>checkbox</td><td></td><td></td></tr>")
                elif kind == "button":
                    rows.append(f"<tr><td>{E(label)}</td><td>button</td><td></td><td></td></tr>")
                else:
                    rows.append(f"<tr><td>{E(label)}</td><td>text</td><td></td><td></td></tr>")
            n = len(rows)
            out.append('<table class="ctl"><thead><tr><th>Control</th><th>Type</th><th>Range</th><th>Step</th></tr></thead><tbody>' + "".join(rows) + "</tbody></table>")
    return "\n".join(out)


def tags_html(sid):
    m = MANIFEST[sid]
    out = [f'<p><b>Namespace ns=2</b> (<code>urn:plcdemo:simulation</code>), folder <code>Simulations/{E(m["folder"])}</code>, string node ids = tag names.</p>']
    for key, title in (("plc_to_sim", "PLC → simulation (the PLC writes)"), ("sim_to_plc", "Simulation → PLC (the PLC reads)")):
        rows = "".join(f"<tr><td><code>{E(t)}</code></td><td>{E(v[0])}</td><td>{E(v[1])}</td></tr>" for t, v in m[key].items())
        out.append(f"<h5>{title} - {len(m[key])} tags</h5><table><thead><tr><th>Tag</th><th>Type</th><th>Description</th></tr></thead><tbody>{rows}</tbody></table>")
    return "\n".join(out)


def toml_text(sid):
    f = next((ROOT / f"{sid}-sim" / "config").glob("*.toml"))
    return f.relative_to(ROOT).as_posix(), f.read_text()


def ports():
    res = {}
    for sid, *_ in SIMS:
        _, txt = toml_text(sid)
        v = tomllib.loads(txt)["visual"]
        res[sid] = (v["port"], v["command_port"])
    return res


PORTS = ports()
NTAGS = {k: len(v["plc_to_sim"]) + len(v["sim_to_plc"]) for k, v in MANIFEST.items()}
TOTAL = sum(NTAGS.values())
HUBCFG = (ROOT / "plc-hub" / "config" / "hub.toml").read_text()

# ------------------------------------------------------------ page
CSS = """
:root{--bg:#fff;--fg:#1c2330;--muted:#5b6678;--line:#d9dee7;--panel:#f4f6fa;--accent:#0b63c5;--code:#eef1f6;--warn:#fff4e0;--warnline:#e0a030}
@media (prefers-color-scheme:dark){:root{--bg:#14171c;--fg:#e2e6ee;--muted:#9aa5b8;--line:#2d3541;--panel:#1b2028;--accent:#6aa9ff;--code:#222934;--warn:#2d2616;--warnline:#a8791f}}
*{box-sizing:border-box} a{color:var(--accent)}
body{margin:0;background:var(--bg);color:var(--fg);font:16px/1.55 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif}
nav{position:fixed;top:0;left:0;bottom:0;width:270px;overflow:auto;padding:20px 16px;background:var(--panel);border-right:1px solid var(--line);font-size:14px}
nav h1{font-size:16px;margin:0 0 12px}
nav a{display:block;color:var(--fg);text-decoration:none;padding:3px 8px;border-radius:5px}
nav a:hover{background:var(--line)}
nav a.sub{padding-left:22px;color:var(--muted)}
main{margin-left:270px;padding:28px 40px 80px;max-width:1100px}
h1.t{font-size:30px;margin:0 0 6px} h2{margin-top:56px;padding-top:12px;border-top:1px solid var(--line);font-size:24px}
h3{margin-top:36px;font-size:19px} h4{margin:26px 0 6px;font-size:16px;color:var(--accent)} h5{margin:16px 0 4px;font-size:14px;color:var(--muted);text-transform:none}
p,li{max-width:80ch} code,pre{font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;font-size:13.5px}
code{background:var(--code);padding:1px 5px;border-radius:4px} pre{background:var(--code);padding:12px 14px;border-radius:8px;overflow:auto;border:1px solid var(--line)} pre code{background:none;padding:0}
table{border-collapse:collapse;margin:8px 0 16px;width:100%;font-size:14.5px} th,td{border:1px solid var(--line);padding:5px 9px;text-align:left;vertical-align:top} th{background:var(--panel)}
table.ctl td:nth-child(2){color:var(--muted);white-space:nowrap}
details{margin:8px 0 14px;border:1px solid var(--line);border-radius:8px;padding:6px 12px;background:var(--panel)} summary{cursor:pointer;font-weight:600}
.note{background:var(--warn);border-left:4px solid var(--warnline);padding:8px 14px;margin:14px 0;border-radius:0 8px 8px 0}
.lead{color:var(--muted);font-size:17px}
@media (max-width:860px){nav{position:static;width:auto;border-right:0;border-bottom:1px solid var(--line)}main{margin-left:0;padding:20px 16px 60px}table{display:block;overflow-x:auto}}
"""


def sim_cards():
    rows = []
    for sid, title, desc, io, topic in SIMS:
        p, c = PORTS[sid]
        rows.append(f"<tr><td><a href='#sim-{sid}'><b>{E(title)}</b></a><br><code>{sid}-sim</code></td><td>{E(desc)}</td><td>{NTAGS[sid]}</td><td>{p} / {c}</td></tr>")
    return "<table><thead><tr><th>Simulation</th><th>What it is</th><th>OPC UA tags</th><th>UDP state / command</th></tr></thead><tbody>" + "".join(rows) + "</tbody></table>"


def run_table():
    rows = []
    for sid, title, *_ in SIMS:
        m = MOCK[sid]
        rows.append(f"<tr><td><code>{sid}-sim/run.sh</code></td><td>{E(m[0])}</td><td><code>{E(m[1])}</code></td></tr>")
    return "<table><thead><tr><th>Script</th><th>Mock PLC does (without <code>--no-mock</code>)</th><th>Extra options of that script</th></tr></thead><tbody>" + "".join(rows) + "</tbody></table>"


def sim_sections():
    out = []
    for sid, title, desc, io, topic in SIMS:
        p, c = PORTS[sid]
        cfgname, cfg = toml_text(sid)
        out.append(f"""
<h3 id="sim-{sid}">{E(title)} <span style="color:var(--muted);font-weight:400">({sid}-sim)</span></h3>
<p>{E(desc)}</p>
<p>Exercise topic: {E(topic)}. UDP ports <code>{p}</code> (state to Godot) and <code>{c}</code> (UI values back). Mock PLC: {E(MOCK[sid][0])}.</p>
{panel_html(sid)}
<details><summary>Configuration file <code>{E(cfgname)}</code> (start-up defaults; restart the simulation after changing it)</summary><pre><code>{E(cfg)}</code></pre></details>
<details><summary>Tags of this simulation ({NTAGS[sid]})</summary>{tags_html(sid)}</details>
""")
    return "\n".join(out)


NAV = [
    ("overview", "Overview", False), ("install", "1  Installation", False), ("inst-req", "Requirements", True), ("inst-python", "Python", True),
    ("inst-godot", "Godot", True), ("inst-get", "Get the project", True), ("inst-test", "First test", True), ("inst-net", "Network / firewall", True),
    ("run", "2  Running the simulations", False), ("run-modes", "Mock PLC or real PLC", True), ("run-all", "All seven together", True),
    ("run-one", "One simulation", True), ("run-manual", "Manual start", True), ("run-plc", "Connecting the PLC", True), ("run-view", "The Godot view", True),
    ("run-trouble", "Troubleshooting", True),
    ("adjust", "3  Adjustment options", False), ("adj-where", "Where settings live", True), ("adj-common", "Common settings", True),
] + [(f"sim-{s}", t, True) for s, t, *_ in SIMS] + [("hubdiag", "Appendix: hub diagnostics", False)]


def nav_html():
    return "<nav><h1>PLC demo simulations</h1>" + "".join(f'<a class="{"sub" if sub else ""}" href="#{i}">{E(t)}</a>' for i, t, sub in NAV) + "</nav>"


PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>PLC Demo Simulations - Documentation</title><style>__CSS__</style></head><body>
__NAV__
<main>
<h1 class="t">PLC demo simulations</h1>
<p class="lead">Seven standalone process simulations for PLC training with a real PLC (CODESYS on a Raspberry Pi): physics and logic in Python, a Godot 4 3D view, all of them served to the PLC by <b>one common OPC UA server</b>. This manual covers installation, running and adjusting them.</p>

<h2 id="overview">Overview</h2>
<pre><code>  PLC (CODESYS, ONE OPC UA client)
        │  OPC UA, TCP 4840
        ▼
  plc-hub   ns=2, __TOTAL__ tags, diagnostics in ns=3
        ▲  OPC UA on localhost, one client per simulation
        │
  simulators   (7 Python processes: model + logic, 100 Hz)   ◄── mock PLC (optional)
        │  UDP: state ▼          ▲ panel values and commands
        ▼
  Godot views  (3D picture + control panel, 7 windows or one window with tabs)</code></pre>
<ul>
<li><b>Simulator</b> (Python, <code>asyncua</code>): the model of the plant. One process per simulation, started by its <code>run.sh</code>.</li>
<li><b>Hub</b> (<code>plc-hub</code>): the single OPC UA server on port <b>4840</b>, namespace <code>urn:plcdemo:simulation</code> (<b>ns=2</b>), all __TOTAL__ tags. The first simulation that starts also starts the hub; it stops 30 s after the last simulation has stopped.</li>
<li><b>Godot view</b>: 3D picture plus control panel (parameters, test aids, faults). It talks to its simulator over UDP, never to the PLC.</li>
<li><b>Mock PLC</b>: a small Python controller that plays the PLC so every simulation can be tried without hardware.</li>
</ul>
__CARDS__

<h2 id="install">1  Installation</h2>
<h3 id="inst-req">Requirements</h3>
<ul>
<li>Linux PC (developed on Ubuntu / Fedora; the start scripts are <code>bash</code>) with a graphics driver that supports OpenGL (the Godot projects use the Compatibility renderer).</li>
<li><b>Python 3.11 or newer</b> (the configuration files are read with <code>tomllib</code>), including <code>venv</code> and <code>pip</code>.</li>
<li><b>Godot 4.2 or newer</b>, standard (not .NET) build. The scripts mention 4.3; any 4.2+ works.</li>
<li>Network access from the PLC to the PC on <b>TCP 4840</b>.</li>
<li>Disk space for the Python environments: asyncua and pytest only; seven simulations use seven small environments (or one shared, see below).</li>
</ul>

<h3 id="inst-python">Python</h3>
<pre><code># Ubuntu / Debian
sudo apt update
sudo apt install python3 python3-venv python3-pip git

# Fedora
sudo dnf install python3 python3-pip git

python3 --version            # must print 3.11 or newer</code></pre>
<p>Each simulation has its own <code>requirements.txt</code> (<code>asyncua&gt;=1.1</code>, <code>pytest&gt;=8</code>). Its <code>run.sh</code> creates <code>.venv</code> in the simulation folder and installs the requirements on the first run, which needs internet access once. To prepare all seven environments in advance (recommended before the first <code>run-all.sh</code>, because pip is slow and the sims start two seconds apart):</p>
<pre><code>for d in ballplate valve transport level intersection jacket robot; do
    python3 -m venv $d-sim/.venv
    $d-sim/.venv/bin/pip install -r $d-sim/requirements.txt
done</code></pre>
<p>Manual setup of one simulation (what <code>run.sh</code> does for you):</p>
<pre><code>cd ballplate-sim
python3 -m venv .venv
. .venv/bin/activate
pip install -r requirements.txt
pytest                      # unit tests, including a real OPC UA round trip</code></pre>
<div class="note">One shared environment instead of seven: create it once (<code>python3 -m venv ~/plcdemo-venv &amp;&amp; ~/plcdemo-venv/bin/pip install -r ballplate-sim/requirements.txt</code>) and start with <code>VENV=$HOME/plcdemo-venv ./run-all.sh</code>.</div>

<h3 id="inst-godot">Godot</h3>
<ol>
<li>Download <b>Godot 4.x, Linux 64-bit, standard version</b> from <a href="https://godotengine.org/download/linux/">godotengine.org/download</a> (a zip with one executable, for example <code>Godot_v4.3-stable_linux.x86_64</code>).</li>
<li>Put it where the start scripts look for it and make it executable:
<pre><code>mkdir -p ~/godot
unzip Godot_v4.3-stable_linux.x86_64.zip -d ~/godot
chmod +x ~/godot/Godot_v4.3-stable_linux.x86_64
~/godot/Godot_v4.3-stable_linux.x86_64 --version</code></pre></li>
<li><code>run.sh</code> finds Godot in this order: <code>--godot &lt;path&gt;</code> or <code>GODOT=&lt;command&gt;</code>, then <code>godot</code> / <code>godot4</code> on the <code>PATH</code>, then <code>~/godot/Godot_v*_linux.x86_64</code>, <code>~/Godot*/Godot_v*</code>, <code>~/Downloads/Godot_v*</code>, then the Flatpak <code>org.godotengine.Godot</code>.</li>
<li>Alternative with Flatpak: <code>flatpak install flathub org.godotengine.Godot</code> (the scripts add <code>--share=network</code> themselves so the UDP link works).</li>
</ol>
<p>The projects need no import step and no editor: the scripts run <code>godot --path &lt;sim&gt;/godot</code>. On a machine without a display (SSH) start the simulators with <code>--no-godot</code> and run Godot on another computer (see “Godot on another computer” below).</p>

<h3 id="inst-get">Get the project</h3>
<pre><code>git clone https://github.com/OSa99666/Claude.git
cd Claude
git checkout claude/optimistic-ramanujan-0bcprr     # development branch with all seven simulations
chmod +x run-all.sh install_desktop_launcher.sh */run.sh */tools/*.sh   # only if the copy lost the execute bits</code></pre>
<p>Folder layout:</p>
<pre><code>plc-hub/          common OPC UA server (hub) and tag manifest
ballplate-sim/ valve-sim/ transport-sim/ level-sim/ intersection-sim/ jacket-sim/ robot-sim/
   config/*.toml  start-up defaults          godot/  3D view + panel (main.gd, main.tscn)
   run.sh         start script               *sim/   simulator package, model and mock PLC
   tools/install_desktop_launcher.sh         tests/  pytest
godot-all/        optional one-window viewer (a tab per simulation)
run-all.sh        start all seven together   install_desktop_launcher.sh   one shortcut for run-all.sh
docs/             this manual (docs/tools/build_docs.py regenerates it)</code></pre>

<h3 id="inst-test">First test (no PLC needed)</h3>
<pre><code>cd ballplate-sim
./run.sh                    # simulator + mock PLC + Godot window</code></pre>
<p>The Godot window opens with the tilting table; the mock PLC holds the ball at the centre. Close the window (or press Ctrl+C) to stop everything; logs are in <code>logs/</code>. Run the automated tests of any simulation with <code>cd &lt;sim&gt;-sim &amp;&amp; .venv/bin/python -m pytest -q</code> (and in <code>plc-hub</code> for the hub).</p>

<h3 id="inst-net">Network and firewall</h3>
<pre><code># Ubuntu
sudo ufw allow 4840/tcp
# Fedora
sudo firewall-cmd --add-port=4840/tcp --permanent &amp;&amp; sudo firewall-cmd --reload</code></pre>
<p>Only TCP 4840 must be reachable from the PLC. The UDP ports between simulator and Godot (see the table above) stay on <code>127.0.0.1</code> unless Godot runs on another computer.</p>
<p><b>Godot on another computer:</b> set <code>[visual] host = "&lt;ip of the Godot computer&gt;"</code> in the simulation's config file and start <code>godot --path &lt;sim&gt;/godot -- --port &lt;state port&gt; --cmd-port &lt;command port&gt;</code> there; Godot answers to whichever address the state comes from.</p>
<h3>Desktop shortcuts</h3>
<pre><code>cd ballplate-sim && tools/install_desktop_launcher.sh --no-mock     # one simulation, real PLC
./install_desktop_launcher.sh --tile                                  # all seven, windows tiled
./install_desktop_launcher.sh --one-window                            # all seven in one window with tabs</code></pre>
<p>The extra arguments are stored in the shortcut and passed on to <code>run.sh</code> / <code>run-all.sh</code>. The launchers are created in <code>~/.local/share/applications</code> and on <code>~/Desktop</code>.</p>

<h2 id="run">2  Running the simulations</h2>
<h3 id="run-modes">Mock PLC or real PLC</h3>
<ul>
<li><code>./run.sh</code> (default) starts the simulator, a <b>mock PLC</b> and the Godot view. Use it to try a simulation or to see what a correct controller does.</li>
<li><code>./run.sh --no-mock</code> starts only the simulator and the view; <b>your PLC</b> connects to <code>opc.tcp://&lt;this-pc&gt;:4840</code>. The window title then reads “… (PLC Controlled)”; with the mock PLC it reads “… (Mock PLC)”.</li>
<li><code>./run.sh --no-godot</code> runs headless (SSH, servers).</li>
</ul>
<p>Without any PLC connected each simulation falls back to a safe behaviour (the table levels itself, the robot waits at the ready position, …).</p>

<h3 id="run-all">All seven simulations together</h3>
<p>One PLC connection controls every simulation at the same time. From the project folder:</p>
<pre><code>./run-all.sh                  # real PLC: seven simulators + seven Godot windows
./run-all.sh --tile           # ... windows arranged in a 4 x 2 grid on the screen
./run-all.sh --one-window     # ONE Godot window with a tab per simulation (godot-all)
./run-all.sh --only level,robot          # only some of them
./run-all.sh --mock           # every simulation with its own mock PLC (demo without PLC)
./run-all.sh --no-godot       # headless
./run-all.sh --godot /path/to/Godot_v4.3-stable_linux.x86_64</code></pre>
<p>The first simulation starts the hub; the others find it. <b>Ctrl+C</b> stops everything. Closing the Godot window of one simulation stops only that simulation (in <code>--one-window</code> mode closing the window stops all). The hub stays up for 30 s after the last simulation ended. Logs: <code>logs/run-all-&lt;sim&gt;.log</code> and each simulation's <code>logs/</code> folder. Options of the shared environment: <code>VENV=&lt;dir&gt;</code>, <code>GODOT=&lt;command&gt;</code>.</p>
<div class="note">With a dead (stopped) simulation its tags show their default value with <b>bad quality</b>; the CODESYS variables freeze and the Data Source Manager flags the data as not current. This is intended.</div>

<h3 id="run-one">One simulation</h3>
<p>Every simulation has a <code>run.sh</code> with the same options:</p>
<table><thead><tr><th>Option</th><th>Meaning</th></tr></thead><tbody>
<tr><td><code>--no-mock</code></td><td>real PLC: no mock PLC, the PLC connects to <code>opc.tcp://&lt;this-pc&gt;:4840</code></td></tr>
<tr><td><code>--no-godot</code></td><td>headless</td></tr>
<tr><td><code>--godot &lt;path&gt;</code></td><td>Godot executable (or environment variable <code>GODOT</code>)</td></tr>
<tr><td><code>--publish-cap-ms &lt;ms&gt;</code></td><td>serve OPC UA clients at least this often even if they ask for 1000 ms (default 20, 0 = off)</td></tr>
<tr><td><code>VENV=&lt;dir&gt;</code> (environment)</td><td>use another Python environment (default <code>./.venv</code>)</td></tr>
</tbody></table>
<p>Simulation specific options (they configure the mock PLC):</p>
__RUNTABLE__
<p>Examples: <code>./ballplate-sim/run.sh --pattern circle</code>, <code>./level-sim/run.sh --mode pi --setpoint 60</code>, <code>./jacket-sim/run.sh --temp-sp 80 --level-sp 0.6 --steps 120</code>, <code>./intersection-sim/run.sh --no-mock</code>.</p>

<h3 id="run-manual">Manual start (three terminals)</h3>
<pre><code>cd ballplate-sim && . .venv/bin/activate
export PYTHONPATH=../plc-hub          # the hub package (run.sh does this for you)
python -m ballplate.sim               # terminal 1: simulator (starts the hub if needed)
python -m ballplate.mock_plc          # terminal 2: mock PLC            (omit for a real PLC)
godot --path godot                    # terminal 3: 3D view + panel
python -m plchub.status               # hub: which simulations are alive, how many PLC clients</code></pre>
<p>The package names are <code>ballplate</code>, <code>valvesim</code>, <code>transportsim</code>, <code>levelsim</code>, <code>intersectionsim</code>, <code>jacketsim</code>, <code>robotsim</code> (<code>python -m &lt;package&gt;.sim</code> and <code>.mock_plc</code>). <code>-v</code> turns on debug logging. For hub-less development set <code>[opcua] mode = "standalone"</code> in the simulation's config; it then runs its own server on <code>endpoint</code>.</p>

<h3 id="run-plc">Connecting the PLC (CODESYS)</h3>
<ol>
<li>Start the simulations with <code>--no-mock</code> (or <code>run-all.sh</code>) and make sure TCP 4840 is open.</li>
<li>In CODESYS add an OPC UA connection in the <b>Data Source Manager</b>: endpoint <code>opc.tcp://&lt;pc-ip&gt;:4840</code>, security <i>None</i>, anonymous login. One connection serves all simulations.</li>
<li>Browse or import the tags: namespace <code>urn:plcdemo:simulation</code> (<b>ns=2</b>), node ids are the string tag names (for example <code>F_YR10</code>, <code>T_FCV10</code>, <code>R_YH01</code>). The complete lists with types and directions are in the appendix of each simulation below and in <code>plc-hub/plchub/manifest.py</code>.</li>
<li>Map the tags to your IO variables (the simulations do not depend on the %I / %Q addresses, only on the tag names).</li>
</ol>
<div class="note"><b>Update rate:</b> the Data Source Manager keeps its subscription time only if it matches the cycle of the <b>DatasourcesTasks</b> task (for example 40 ms subscription with a 10 ms task). Otherwise it falls back to 1000 ms. The hub serves slow clients faster anyway (<code>publishing_interval_cap_ms = 20</code>), but match the two settings for the best result. Details: <code>ballplate-sim/codesys/README.md</code>.</div>
<p>Useful checks: <code>python -m plchub.status</code> (alive simulations, PLC clients), <code>plc-hub/logs/hub.log</code>, and <code>python -m tools.browse_nodes opc.tcp://&lt;pc&gt;:4840</code> / <code>python -m tools.rate_check opc.tcp://&lt;pc&gt;:4840</code> inside <code>ballplate-sim</code> (browse the server, measure the update rate).</p>

<h3 id="run-view">The Godot view</h3>
<ul>
<li><b>Camera</b> (all views): mouse drag orbits, middle-drag pans, wheel zooms; keys: arrows pan, <kbd>Shift</kbd>+arrows orbit, <kbd>+</kbd> / <kbd>-</kbd> (or PageUp / PageDown) zoom, <kbd>Home</kbd> resets the view. A hint line is shown at the bottom.</li>
<li><b>Panel</b> (right): semi-transparent, organised in tabs; the values are sent to the simulator immediately. “Waiting for simulator on UDP port …” means the simulator is not running yet.</li>
<li><b>HUD</b> (top left): current state, PLC command / feedback values, scoreboards and fault messages.</li>
<li><b>One-window viewer</b> (<code>run-all.sh --one-window</code>): one tab per simulation; only the visible tab gets the keyboard and mouse; the window title shows the active simulation.</li>
</ul>

<h3 id="run-trouble">Troubleshooting</h3>
<table><thead><tr><th>Symptom</th><th>Check</th></tr></thead><tbody>
<tr><td><code>python3 -m venv</code> fails</td><td>Ubuntu: <code>sudo apt install python3-venv</code></td></tr>
<tr><td>“Godot not found”</td><td>install it as described above or pass <code>--godot &lt;path&gt;</code> / <code>GODOT=…</code>; the simulator keeps running without a view</td></tr>
<tr><td>Godot window shows “Waiting for simulator …”</td><td>the simulator is not running or uses other UDP ports; check <code>logs/sim.log</code></td></tr>
<tr><td>“server did not come up”</td><td>another program uses TCP 4840 (the launcher refuses a foreign server); look at <code>logs/sim.log</code> and <code>plc-hub/logs/hub.log</code></td></tr>
<tr><td>PLC cannot connect</td><td>firewall (TCP 4840), the PC's IP address, simulations started with <code>--no-mock</code>; <code>python -m plchub.status</code> shows the PLC client count</td></tr>
<tr><td>PLC values arrive once per second</td><td>subscription time and DatasourcesTasks cycle do not match (see above)</td></tr>
<tr><td>A simulation's PLC variables are frozen</td><td>that simulation is not running (tags have bad quality) or its process died: <code>python -m plchub.status</code>, <code>logs/sim.log</code></td></tr>
<tr><td>Window title still shows “(DEBUG)”</td><td>the title is re-applied every 0.5 s; if it persists, Godot is a debug build that rewrote it – tell the maintainer</td></tr>
<tr><td>Everything is slow with seven windows</td><td>use <code>--one-window</code> (only the visible tab is rendered) or <code>--no-godot</code> for the simulations you do not look at</td></tr>
</tbody></table>

<h2 id="adjust">3  Adjustment options</h2>
<h3 id="adj-where">Where settings live</h3>
<table><thead><tr><th>Where</th><th>What</th><th>When it takes effect</th></tr></thead><tbody>
<tr><td><b>Godot panel</b></td><td>process parameters, test aids, faults, scenarios, forced values</td><td>immediately while running; not stored (the next start uses the defaults from the config file)</td></tr>
<tr><td><b><code>&lt;sim&gt;-sim/config/*.toml</code></b></td><td>start-up defaults of the parameters, scaling, ports, OPC UA mode, seeds</td><td>after restarting that simulation</td></tr>
<tr><td><b><code>plc-hub/config/hub.toml</code></b></td><td>the common server: port, namespaces, stop delay, heartbeat, subscription cap</td><td>after the hub has stopped and restarted</td></tr>
<tr><td><b><code>run.sh</code> / <code>run-all.sh</code> options</b></td><td>mock PLC behaviour, publishing cap, which Godot, which simulations</td><td>at start</td></tr>
</tbody></table>
<h3 id="adj-common">Common settings (every config file)</h3>
<table><thead><tr><th>Section / key</th><th>Meaning</th></tr></thead><tbody>
<tr><td><code>[opcua] mode</code></td><td><code>"hub"</code> (default, shared server on 4840) or <code>"standalone"</code> (own server on <code>endpoint</code>, used by tests / development)</td></tr>
<tr><td><code>[opcua] publishing_interval_cap_ms</code></td><td>standalone mode: serve clients at least this often (0 = exactly what they ask for)</td></tr>
<tr><td><code>[opcua] username / password</code></td><td>optional login for standalone mode (the hub accepts anonymous clients)</td></tr>
<tr><td><code>[sim] cycle_ms</code></td><td>exchange / visualisation period (default 10 ms)</td></tr>
<tr><td><code>[sim] seed</code> / <code>random_seed</code></td><td>random test signals / traffic / item sequence: 0 = different every start, otherwise repeatable</td></tr>
<tr><td><code>[visual] host / port / command_port / enabled</code></td><td>where the simulator sends the state (Godot), where it listens for the panel values, switch the view off</td></tr>
</tbody></table>
<details><summary>Hub configuration <code>plc-hub/config/hub.toml</code></summary><pre><code>__HUBCFG__</code></pre></details>
<p>Every Godot panel value that is also a configuration default is listed below under its simulation. Never put passwords or tokens into the repository.</p>
__SIMS__

<h2 id="hubdiag">Appendix: hub diagnostics</h2>
<p>Namespace <code>urn:plcdemo:hub</code> (ns=3): <code>Hub/PlcClients</code> (number of PLC / non-simulation OPC UA sessions), <code>Hub/&lt;sim&gt;/Alive</code> and <code>Hub/&lt;sim&gt;/Heartbeat</code> per simulation. <code>python -m plchub.status</code> (with <code>PYTHONPATH=plc-hub</code>) prints them. A simulation without heartbeat for 1 s counts as dead and its simulation → PLC tags show the default value with bad quality (<code>BadNoCommunication</code>).</p>
<p>See also: <a href="git-cheatsheet.html">Git cheat sheet</a>.</p>
<p style="color:var(--muted);font-size:13px">Generated by <code>docs/tools/build_docs.py</code> from the repository (tag tables from <code>plc-hub/plchub/manifest.py</code>, panel controls from the <code>godot/main.gd</code> files, defaults from the <code>config/*.toml</code> files). Regenerate after changes.</p>
</main></body></html>
"""

page = (PAGE.replace("__CSS__", CSS).replace("__NAV__", nav_html()).replace("__TOTAL__", str(TOTAL)).replace("__CARDS__", sim_cards())
        .replace("__RUNTABLE__", run_table()).replace("__HUBCFG__", E(HUBCFG)).replace("__SIMS__", sim_sections()))
out = ROOT / "docs" / "index.html"
out.write_text(page)
print("wrote", out, len(page) // 1024, "KiB")
