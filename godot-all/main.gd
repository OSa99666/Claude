extends Control
## All seven simulation views in ONE window: a tab per simulation.  Each tab is a SubViewport with its own 3D world that
## hosts the simulation's own scene (sims/<id>/main.tscn, copied by tools/sync.py from <sim>-sim/godot/).  The simulators
## are separate Python processes (UDP as before); this program only replaces the seven Godot windows.
## Command line (after --):  --mode mock|plc   (passed on to the scenes through their own argument parsing)

var tabs := TabContainer.new()
var viewports: Array = []
var titles: Array = []
var plc_mode := "plc"


func _ready() -> void:
	var args := OS.get_cmdline_user_args()
	for i in args.size():
		if args[i] == "--mode" and i + 1 < args.size():
			plc_mode = args[i + 1]
	tabs.set_anchors_preset(Control.PRESET_FULL_RECT)
	tabs.tab_changed.connect(_on_tab_changed)
	add_child(tabs)
	var f := FileAccess.open("res://sims/sims.json", FileAccess.READ)
	if f == null:
		push_error("res://sims/sims.json missing: run godot-all/tools/sync.py first (run-all.sh --one-window does that)")
		return
	var index = JSON.parse_string(f.get_as_text())
	for e in index:
		var svc := SubViewportContainer.new()
		svc.name = str(e["id"]).capitalize()
		svc.stretch = true
		svc.focus_mode = Control.FOCUS_ALL
		var sv := SubViewport.new()
		sv.own_world_3d = true                          # every simulation has its own 3D world (lights, environment, camera)
		sv.size = Vector2i(1280, 720)
		sv.handle_input_locally = true
		svc.add_child(sv)
		tabs.add_child(svc)
		var scene := load("res://sims/%s/main.tscn" % e["id"]) as PackedScene
		var inst := scene.instantiate()
		inst.set_meta("embedded", true)                 # the scene must not touch the window title
		inst.set("port", int(e["port"]))
		inst.set("cmd_port", int(e["cmd_port"]))
		sv.add_child(inst)
		viewports.append(sv)
		titles.append(str(e["title"]))
	var timer := Timer.new()                            # Godot re-applies its own title, so keep ours
	timer.wait_time = 0.5
	timer.autostart = true
	timer.timeout.connect(_set_title)
	add_child(timer)
	_on_tab_changed(0)


## The simulations' panels and HUDs are laid out for a 1080 pixel high view: on a higher window their 2D part is enlarged in proportion
## (size_2d_override with stretch; the 3D picture keeps the full resolution).
func _update_scale() -> void:
	var wk := maxf(1.0, float(get_window().size.y) / 1080.0)
	var fs := roundi(16.0 * wk)                         # the tab headers live in the root window, which is not content-scaled: scale their font
	if tabs.get_theme_font_size("font_size") != fs:
		tabs.add_theme_font_size_override("font_size", fs)
	for sv in viewports:
		var v := sv as SubViewport
		var k := maxf(1.0, float(v.size.y) / 1080.0)
		var want := Vector2i(roundi(float(v.size.x) / k), roundi(float(v.size.y) / k))
		if v.size_2d_override != want:
			v.size_2d_override = want
		v.size_2d_override_stretch = true


func _process(_delta: float) -> void:
	_update_scale()


func _on_tab_changed(idx: int) -> void:
	for i in viewports.size():
		(viewports[i] as SubViewport).gui_disable_input = i != idx      # only the visible simulation gets the keyboard / mouse
	if idx >= 0 and idx < tabs.get_child_count():
		(tabs.get_child(idx) as Control).grab_focus()
	_set_title()


func _set_title() -> void:
	var idx := tabs.current_tab
	var tname := str(titles[idx]) if idx >= 0 and idx < titles.size() else "Simulations"
	DisplayServer.window_set_title("PLC Demo Simulations - %s  (%s)" % [tname, "Mock PLC" if plc_mode == "mock" else "PLC Controlled"])
