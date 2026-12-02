extends Node3D
## Robot cell simulation: 3D view + user interface.
##
## All logic runs in the Python simulator (robotsim).  This program
##  * receives the state as JSON over UDP (default port 9882) and draws it,
##  * sends the parameter/command values from the panel back to the simulator
##    (UDP, port 9883, to the address the state packets come from).
##
## The robot (orange) is NOT controlled by the PLC: it runs its own sequence and exchanges commands / states with the PLC (R_XR / R_YR).  The PLC
## controls the gripper at the end of the arm, the holder (clamp at the first transport position, where the robot processes the device) and the
## transport motor.  The robot picks the item from the store (left, arm along -X), rotates 90 degrees and puts it into the holder above the
## transport (arm along +Z), processes it and returns; the PLC then opens the holder and the transport carries the item to the green bin.
##
## Run:  godot --path godot -- [--port 9882] [--cmd-port 9883]

var port := 9882
var cmd_port := 9883
var udp := PacketPeerUDP.new()
var cmd := PacketPeerUDP.new()
var sim_host := ""

const PIVOT_Y := 0.75
const R0 := 1.35                    # tip distance with the arm retracted (extension 0 %)
const R_MAX := 3.35                 # tip distance fully extended (100 %)
const GRIP_SLOT := Vector2(36.0, 3.6)   # tool rack: turret angle (deg) and radius of the parked gripper
const GUN_SLOT := Vector2(50.0, 3.6)    # ... and of the paint gun
const JAW_Y := 0.19                    # jaw centre height above the grip point (jaws reach up into the gripper rod)
const RACK_Y := 0.84                    # grip point height of a parked tool
const SHOULDER := Vector3(0.25, 0.45, 0.0)   # A2 axis, relative to the turret (arm_pivot)
const L1 := 2.0                     # upper arm
const L2 := 2.0                     # forearm
const LW := 0.55                    # wrist centre -> grip point (tool pointing down)
const TOOL_LOW := 0.78              # grip point height at pickup / drop (item mid-height)
const TOOL_HIGH := 1.25             # grip point height while travelling
const ITEM_OFF := 0.4               # item centre beyond the gripper tip
const CONV_Z := 3.75                # transport centre line = item position at the holder
const STORE_X := -3.75              # item position at the store (pickup)
const BELT_TOP := 0.5               # belt / store surface (conveyor on legs like the transport simulation)
const ITEM_W := 0.6
const ITEM_H := 0.48
const ITEM_GREY := Color8(0xD0, 0xD0, 0xD0)   # untreated item (colour of the untreated item in the transport simulation)
const ITEM_BLUE := Color8(0x00, 0x00, 0x65)   # painted: the blue of the transport simulation (type 1)
const PAINT_S := 0.36               # share of the processing time: spraying starts / ends
const PAINT_E := 0.66

var arm_pivot := Node3D.new()
var shoulder := Node3D.new()        # A2 (upper arm), A3 (forearm), A5 (wrist) joints of the 6-axis arm
var elbow := Node3D.new()
var wrist := Node3D.new()
var a4_part := Node3D.new()         # A4 / A6 roll joints (visual; the planar motion needs no roll)
var a6_part := Node3D.new()
var grip_node := Node3D.new()
var jaw_a := MeshInstance3D.new()
var jaw_b := MeshInstance3D.new()
var carried_item: Node3D
var store_item: Node3D
var beam := MeshInstance3D.new()
var beam_mat := StandardMaterial3D.new()
var clamp_a := MeshInstance3D.new()
var gripper_vis := Node3D.new()     # gripper (body + jaws) on the tool flange
var park_gripper := Node3D.new()    # gripper parked on the tool rack
var tool_gun := Node3D.new()        # paint gun on the tool flange
var rack_gun := Node3D.new()        # paint gun parked on the tool rack
var motor_mat := StandardMaterial3D.new()
var falls: Array = []               # items rolling off the belt end into the green bin
var bin_items: Array = [null, null, null, null]
var fall_count := 0
var last_delivered := -1
const BIN_SLOTS := [Vector2(4.0, -0.34), Vector2(4.0, 0.34), Vector2(4.65, -0.34), Vector2(4.65, 0.34)]
var stripes: Array = []
var stripe_off := 0.0
var BELT_X0 := -0.6
var BELT_LEN := 4.22                # ends where the model removes the item (position 360 ticks = 3.6 m)
var clamp_b := MeshInstance3D.new()
var item_nodes: Array[Node3D] = []
var item_mesh: ArrayMesh
var leds := {}
var state_label: Label3D
var cam := Camera3D.new()

var hud := Label.new()
var panel := PanelContainer.new()
var controls := {}
var reset_seq := 0
var clear_transport_seq := 0
var ui_ready := false
var send_timer := 0.0
var msg := {}
var last_rx_ms := -100000

const METAL := Color(0.6, 0.63, 0.68)
const FLOOR := Color(0.74, 0.74, 0.74)
const FLOOR_DARK := Color(0.52, 0.52, 0.53)
const ORANGE := Color(1.0, 0.5, 0.2)
const ORANGE_DARK := Color(0.85, 0.38, 0.05)
const BELT := Color(0.3, 0.3, 0.32)
const BIN := Color(0.55, 0.65, 0.52)
const PATH := Color(0.35, 0.45, 0.25)
const LED_HIGH := Color8(0x00, 0x65, 0x00)      # dark green: High
const LED_LOW := Color8(0x65, 0x65, 0x00)       # dark yellow: Low
const LED_MOTOR := Color8(0x65, 0x00, 0x65)

const XR_NAMES := {0: "-", 1: "ready for processing", 2: "open gripper", 3: "close gripper", 5: "cleared store", 6: "open holder", 7: "close holder", 8: "processing done"}
const YR_NAMES := {0: "-", 1: "item ready", 2: "gripper open", 3: "gripper closed", 4: "holder open", 5: "holder closed", 6: "go to ready", 7: "CONTROL FAULT"}

var yaw := 0.35
var pitch := 0.85
var dist := 13.0
var target := Vector3(-0.2, 0.0, 1.4)


var plc_mode := "plc"                  # --mode mock|plc from run.sh: who controls the simulation


## Window title: the project name and who controls the simulation.  DisplayServer is used directly so that Godot does
## not append its own " (DEBUG)" suffix.
func _set_window_title() -> void:
	if has_meta("embedded"):                        # hosted in the one-window viewer (godot-all): it sets the title
		return
	var base := str(ProjectSettings.get_setting("application/config/name", "Simulation"))
	DisplayServer.window_set_title("%s  (%s)" % [base, "Mock PLC" if plc_mode == "mock" else "PLC Controlled"])


## UI scale: the panel and HUD were laid out for a 1080 pixel high window; on a higher window everything is enlarged in proportion
## (3D keeps the full resolution; at 1080 or below nothing changes).
func _apply_ui_scale() -> void:
	if has_meta("embedded"):
		return                                          # hosted in the one-window viewer: it scales its own viewports
	var w := get_window()
	w.content_scale_mode = Window.CONTENT_SCALE_MODE_CANVAS_ITEMS
	w.content_scale_size = Vector2i.ZERO
	w.content_scale_factor = maxf(1.0, float(w.size.y) / 1080.0)


func _ready() -> void:
	var args := OS.get_cmdline_user_args()
	for i in args.size():
		if args[i] == "--port" and i + 1 < args.size():
			port = int(args[i + 1])
		elif args[i] == "--cmd-port" and i + 1 < args.size():
			cmd_port = int(args[i + 1])
		elif args[i] == "--mode" and i + 1 < args.size():
			plc_mode = args[i + 1]
	_set_window_title()
	call_deferred("_set_window_title")
	_apply_ui_scale()
	if not has_meta("embedded"):
		get_window().size_changed.connect(_apply_ui_scale)
	var title_timer := Timer.new()                              # Godot re-applies its own title (with " (DEBUG)") at startup / on focus changes
	title_timer.wait_time = 0.5
	title_timer.autostart = true
	title_timer.timeout.connect(_set_window_title)
	add_child(title_timer)
	var err := udp.bind(port)
	if err != OK:
		push_error("cannot bind UDP port %d (error %d)" % [port, err])

	var env := Environment.new()
	env.background_mode = Environment.BG_COLOR
	env.background_color = Color(0.12, 0.13, 0.16)
	env.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	env.ambient_light_color = Color(0.6, 0.62, 0.66)
	var we := WorldEnvironment.new()
	we.environment = env
	add_child(we)
	var sun := DirectionalLight3D.new()
	sun.rotation_degrees = Vector3(-55, 35, 0)
	add_child(sun)

	_build_cell()
	add_child(cam)
	cam.current = true
	_update_camera()
	_save_home()

	var layer := CanvasLayer.new()
	hud.position = Vector2(12, 8)
	hud.add_theme_font_size_override("font_size", 16)
	hud.add_theme_color_override("font_color", Color(0.95, 0.95, 0.95))
	layer.add_child(hud)
	_add_help(layer)
	_build_panel(layer)
	add_child(layer)


# ------------------------------------------------------------------ 3D scene
func _mat(c: Color, alpha := 1.0, metal := 0.0) -> StandardMaterial3D:
	var m := StandardMaterial3D.new()
	m.albedo_color = Color(c.r, c.g, c.b, alpha)
	m.metallic = metal
	m.roughness = 0.5
	if alpha < 1.0:
		m.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	return m






func _cyl(r: float, h: float, pos: Vector3, mat: Material, rot := Vector3.ZERO) -> MeshInstance3D:
	var mi := MeshInstance3D.new()
	var m := CylinderMesh.new()
	m.top_radius = r
	m.bottom_radius = r
	m.height = h
	m.radial_segments = 48
	mi.mesh = m
	mi.material_override = mat
	mi.position = pos
	mi.rotation_degrees = rot
	add_child(mi)
	return mi






func _label3d(text: String, pos: Vector3, size := 36) -> Label3D:
	var lab := Label3D.new()
	lab.text = text
	lab.font_size = size
	lab.pixel_size = 0.004
	lab.billboard = BaseMaterial3D.BILLBOARD_ENABLED
	lab.modulate = Color(0.6, 0.65, 0.75)
	lab.horizontal_alignment = HORIZONTAL_ALIGNMENT_LEFT
	lab.position = pos
	add_child(lab)
	return lab




func _box(size: Vector3, pos: Vector3, mat: Material, parent: Node = null) -> MeshInstance3D:
	var mi := MeshInstance3D.new()
	mi.mesh = _rbox_mesh(size, minf(0.02, 0.3 * minf(size.x, minf(size.y, size.z))))
	mi.material_override = mat
	mi.position = pos
	(parent if parent != null else self).add_child(mi)
	return mi




## Cylinder with its axis along Z (joint axis of the arm), added to `parent`.
func _arm_cyl(r: float, len: float, pos: Vector3, mat: Material, parent: Node3D) -> MeshInstance3D:
	var mi := MeshInstance3D.new()
	var m := CylinderMesh.new()
	m.top_radius = r
	m.bottom_radius = r
	m.height = len
	m.radial_segments = 32
	mi.mesh = m
	mi.material_override = mat
	mi.position = pos
	mi.rotation_degrees = Vector3(90, 0, 0)
	parent.add_child(mi)
	return mi


var rbox_cache := {}


## Box with slightly rounded edges and corners (exact: an inner box grown by radius r), cached per size.
func _rbox_mesh(size: Vector3, r: float) -> ArrayMesh:
	var key := "%.4f,%.4f,%.4f,%.4f" % [size.x, size.y, size.z, r]
	if rbox_cache.has(key):
		return rbox_cache[key]
	var h := size / 2.0
	var rr := minf(r, minf(h.x, minf(h.y, h.z)) * 0.99)
	var k := 3
	var axes: Array = []
	for ai in 3:
		var hh: float = h[ai]
		var coords := PackedFloat32Array()
		for j in k + 1:
			coords.append(-hh + rr * float(j) / float(k))
		for j in k + 1:
			coords.append(hh - rr + rr * float(j) / float(k))
		axes.append(coords)
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	for a in 3:
		var b := (a + 1) % 3
		var c := (a + 2) % 3
		for sgn in [-1.0, 1.0]:
			var cb: PackedFloat32Array = axes[b]
			var cc: PackedFloat32Array = axes[c]
			var nb := cb.size()
			var nc := cc.size()
			var pts: Array = []
			var nrm: Array = []
			for i in nb:
				for j in nc:
					var q := Vector3.ZERO
					q[a] = float(sgn) * h[a]
					q[b] = cb[i]
					q[c] = cc[j]
					var inner := Vector3(clampf(q.x, -h.x + rr, h.x - rr), clampf(q.y, -h.y + rr, h.y - rr), clampf(q.z, -h.z + rr, h.z - rr))
					var nn := (q - inner).normalized()
					pts.append(inner + nn * rr)
					nrm.append(nn)
			for i in nb - 1:
				for j in nc - 1:
					var i00 := i * nc + j
					var i01 := i * nc + j + 1
					var i10 := (i + 1) * nc + j
					var i11 := (i + 1) * nc + j + 1
					for tri in [[i00, i01, i11], [i00, i11, i10]]:
						var t0: int = tri[0]
						var t1: int = tri[1]
						var t2: int = tri[2]
						var v0: Vector3 = pts[t0]
						var v1: Vector3 = pts[t1]
						var v2: Vector3 = pts[t2]
						if (v1 - v0).cross(v2 - v0).dot(nrm[t0]) > 0.0:       # Godot: clockwise seen from outside = front face
							var tmp := t1
							t1 = t2
							t2 = tmp
						for idx in [t0, t1, t2]:
							st.set_normal(nrm[idx])
							st.add_vertex(pts[idx])
	var mesh := st.commit()
	rbox_cache[key] = mesh
	return mesh


var rcyl_cache := {}


## Cylinder along Z (centre at the origin) with rounded end edges of radius e: a lathe of a profile with two rounded corners.
func _rcyl_mesh(radius: float, length: float, e: float) -> ArrayMesh:
	var key := "%.4f,%.4f,%.4f" % [radius, length, e]
	if rcyl_cache.has(key):
		return rcyl_cache[key]
	var hl := length / 2.0
	var ee := minf(e, minf(radius, hl) * 0.99)
	var k := 4
	var prof: Array = []                                     # [rho, z, normal rho, normal z]
	prof.append([0.0, -hl, 0.0, -1.0])
	prof.append([radius - ee, -hl, 0.0, -1.0])
	for j in range(1, k + 1):                                # lower corner, -90 .. 0 degrees
		var th := -PI / 2.0 + (PI / 2.0) * float(j) / float(k)
		prof.append([radius - ee + ee * cos(th), -hl + ee + ee * sin(th), cos(th), sin(th)])
	for j in range(0, k + 1):                                # upper corner, 0 .. 90 degrees
		var th2 := (PI / 2.0) * float(j) / float(k)
		prof.append([radius - ee + ee * cos(th2), hl - ee + ee * sin(th2), cos(th2), sin(th2)])
	prof.append([0.0, hl, 0.0, 1.0])
	var segs := 28
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	for i in prof.size() - 1:
		var pa: Array = prof[i]
		var pb: Array = prof[i + 1]
		for sg in segs:
			var f0 := TAU * float(sg) / float(segs)
			var f1 := TAU * float(sg + 1) / float(segs)
			var va: Array = []
			var na: Array = []
			for q in [[pa, f0], [pb, f0], [pb, f1], [pa, f1]]:
				var pr: Array = q[0]
				var f: float = q[1]
				va.append(Vector3(float(pr[0]) * cos(f), float(pr[0]) * sin(f), float(pr[1])))
				na.append(Vector3(float(pr[2]) * cos(f), float(pr[2]) * sin(f), float(pr[3])))
			for tri in [[0, 1, 2], [0, 2, 3]]:
				var t0: int = tri[0]
				var t1: int = tri[1]
				var t2: int = tri[2]
				var v0: Vector3 = va[t0]
				var v1: Vector3 = va[t1]
				var v2: Vector3 = va[t2]
				if (v1 - v0).cross(v2 - v0).length() < 0.0000001:
					continue                                   # degenerate triangle at the axis
				if (v1 - v0).cross(v2 - v0).dot(na[t0]) > 0.0:     # Godot: clockwise seen from outside = front face
					var tmp := t1
					t1 = t2
					t2 = tmp
				for idx in [t0, t1, t2]:
					st.set_normal(na[idx])
					st.add_vertex(va[idx])
	var mesh := st.commit()
	rcyl_cache[key] = mesh
	return mesh


## Motor with rounded housing, cooling fins and a fan cover at the NON-drive end, flange and shaft at the drive end.
## `drive_dir` = direction from the motor towards its drive end (the shaft points at the belt).  Returns the housing
## (its colour shows running / tripped); the motor is 0.2 m long, 0.07 m radius at scale 1, centred at `pos` like the plain cylinder it replaces.
func _add_motor(pos: Vector3, drive_dir: Vector3, sc := 1.0) -> MeshInstance3D:
	var root := Node3D.new()
	root.position = pos
	root.scale = Vector3.ONE * sc
	root.rotation.y = atan2(drive_dir.x, drive_dir.z)         # local +Z = drive end
	add_child(root)
	var metal := _mat(METAL, 1.0, 0.5)
	var body := MeshInstance3D.new()
	body.mesh = _rcyl_mesh(0.07, 0.12, 0.012)
	body.material_override = _mat(METAL, 1.0, 0.5)
	body.position = Vector3(0, 0, 0.015)                      # housing from z = -0.045 to 0.075
	root.add_child(body)
	var cover := MeshInstance3D.new()                          # fan cover at the non-drive end
	cover.mesh = _rcyl_mesh(0.058, 0.055, 0.014)
	cover.material_override = metal
	cover.position = Vector3(0, 0, -0.0725)
	root.add_child(cover)
	var flange := MeshInstance3D.new()                         # drive-end shield
	flange.mesh = _rcyl_mesh(0.07, 0.02, 0.006)
	flange.material_override = metal
	flange.position = Vector3(0, 0, 0.085)
	root.add_child(flange)
	var shaft := MeshInstance3D.new()
	var sm := CylinderMesh.new()
	sm.top_radius = 0.012
	sm.bottom_radius = 0.012
	sm.height = 0.04
	shaft.mesh = sm
	shaft.material_override = _mat(Color(0.8, 0.8, 0.85), 1.0, 0.8)
	shaft.rotation_degrees = Vector3(90, 0, 0)
	shaft.position = Vector3(0, 0, 0.115)
	root.add_child(shaft)
	# cooling fins along the rear half of the housing (not on top, where the LEDs sit) and ribs on the fan cover
	var fin_mesh := _rbox_mesh(Vector3(0.006, 0.014, 0.07), 0.002)
	var rib_mesh := _rbox_mesh(Vector3(0.005, 0.01, 0.05), 0.0015)
	for i in 20:
		var a := TAU * float(i) / 20.0
		if absf(wrapf(a - PI / 2.0, -PI, PI)) < 0.65:
			continue
		var fin := MeshInstance3D.new()
		fin.mesh = fin_mesh
		fin.material_override = metal
		fin.position = Vector3(0.075 * cos(a), 0.075 * sin(a), -0.005)
		fin.rotation.z = a - PI / 2.0
		root.add_child(fin)
	for i in 12:
		var a2 := TAU * float(i) / 12.0
		var rib := MeshInstance3D.new()
		rib.mesh = rib_mesh
		rib.material_override = metal
		rib.position = Vector3(0.061 * cos(a2), 0.061 * sin(a2), -0.07)
		rib.rotation.z = a2 - PI / 2.0
		root.add_child(rib)
	return body



func _sphere(r: float, pos: Vector3, mat: Material, parent: Node) -> MeshInstance3D:
	var mi := MeshInstance3D.new()
	var m := SphereMesh.new()
	m.radius = r
	m.height = 2.0 * r
	m.radial_segments = 16
	m.rings = 8
	mi.mesh = m
	mi.material_override = mat
	mi.position = pos
	parent.add_child(mi)
	return mi




func _spow(v: float, e: float) -> float:
	return signf(v) * pow(absf(v), e)


## Rounded box: superellipsoid with half sizes a (x), b (z), c (y); exponents < 1 give a box with rounded edges, 1 an ellipsoid.
func _superellipsoid(a: float, b: float, c: float, e1: float, e2: float, n_lat := 14, n_lon := 32) -> ArrayMesh:
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	var pts: Array = []
	var nrm: Array = []
	for i in n_lat + 1:
		var th := -PI / 2.0 + PI * float(i) / float(n_lat)
		for j in n_lon + 1:
			var ph := -PI + TAU * float(j) / float(n_lon)
			pts.append(Vector3(a * _spow(cos(th), e1) * _spow(cos(ph), e2), c * _spow(sin(th), e1), b * _spow(cos(th), e1) * _spow(sin(ph), e2)))
			var n := Vector3(_spow(cos(th), 2.0 - e1) * _spow(cos(ph), 2.0 - e2) / a, _spow(sin(th), 2.0 - e1) / c, _spow(cos(th), 2.0 - e1) * _spow(sin(ph), 2.0 - e2) / b)
			nrm.append(n.normalized() if n.length() > 0.00001 else Vector3.UP)
	var w := n_lon + 1
	for i in n_lat:
		for j in n_lon:
			var i00 := i * w + j
			var i01 := i * w + j + 1
			var i10 := (i + 1) * w + j
			var i11 := (i + 1) * w + j + 1
			for tri in [[i00, i01, i11], [i00, i11, i10]]:
				var t0: int = tri[0]
				var t1: int = tri[1]
				var t2: int = tri[2]
				var v0: Vector3 = pts[t0]
				var v1: Vector3 = pts[t1]
				var v2: Vector3 = pts[t2]
				if (v1 - v0).cross(v2 - v0).dot(nrm[t0]) > 0.0:       # Godot: clockwise seen from outside = front face
					var tmp := t1
					t1 = t2
					t2 = tmp
				for idx in [t0, t1, t2]:
					st.set_normal(nrm[idx])
					st.add_vertex(pts[idx])
	return st.commit()




func _blob(mesh: Mesh, pos: Vector3, mat: Material, parent: Node3D) -> MeshInstance3D:
	var mi := MeshInstance3D.new()
	mi.mesh = mesh
	mi.material_override = mat
	mi.position = pos
	parent.add_child(mi)
	return mi



func _make_item() -> Node3D:
	# the untreated item of the transport simulation: a rounded block (grey until it is painted)
	if item_mesh == null:
		item_mesh = _rbox_mesh(Vector3(ITEM_W, ITEM_H, ITEM_W), 0.06)
	var root := Node3D.new()
	var mat := _mat(ITEM_GREY, 1.0, 0.1)
	root.set_meta("mat", mat)
	_blob(item_mesh, Vector3(0, ITEM_H / 2.0, 0), mat, root)
	add_child(root)
	return root


func _led_at(key: String, parent: Node3D, pos: Vector3, rad := 0.05) -> void:
	var s := _sphere(rad, pos, _mat(METAL, 1.0, 0.5), parent)
	leds[key] = s


func _caption(text: String, parent: Node3D, pos: Vector3, size := 24) -> void:
	var lab := Label3D.new()
	lab.text = text
	lab.font_size = size
	lab.pixel_size = 0.004
	lab.billboard = BaseMaterial3D.BILLBOARD_ENABLED
	lab.modulate = Color(0.6, 0.65, 0.75)
	lab.position = pos
	parent.add_child(lab)


func _set_led(key: String, on: bool, colour: Color) -> void:
	var mi: MeshInstance3D = leds[key]
	var mat := mi.material_override as StandardMaterial3D
	mat.albedo_color = colour if on else METAL
	mat.emission_enabled = on
	mat.emission = colour
	mat.emission_energy_multiplier = 1.5


## World position of a point at turret angle `rot_deg` (0 = store, 90 = transport) and radius r.
func _polar(rot_deg: float, r: float, y: float) -> Vector3:
	return Vector3(-r * cos(deg_to_rad(rot_deg)), y, r * sin(deg_to_rad(rot_deg)))


## Gripper model on a parent: body + two jaws (jaws open / close along the local Z axis).  Returns [jaw_a, jaw_b].
func _gripper_model(parent: Node3D, mat: Material, jaw_scale := 1.0) -> Array:
	_rod(1.2, 0.07, Vector3(0.0, 0.27, 0.0), mat, parent, Vector3.ZERO)                          # horizontal rod (axis Z)
	var jaws: Array = []
	for sgn in [1.0, -1.0]:                                                                       # short jaws, sliding inside the rod
		var jh := 0.1 + 0.12 * jaw_scale                                       # 0.1 inside the rod + 0.12 (x jaw_scale) visible
		jaws.append(_box(Vector3(0.1, jh, 0.08), Vector3(0.0, 0.3 - jh / 2.0, float(sgn) * 0.5), mat, parent))
	return jaws


## Rod with square profile and rounded edges (size: x = length direction).
func _sq_rod(size: Vector3, pos: Vector3, mat: Material, parent: Node3D) -> MeshInstance3D:
	var mi := MeshInstance3D.new()
	mi.mesh = _rbox_mesh(size, minf(0.05, 0.4 * minf(size.y, size.z)))
	mi.material_override = mat
	mi.position = pos
	parent.add_child(mi)
	return mi


## Rounded rod (cylinder with rounded ends); the mesh axis is Z, `rot_deg` turns it (e.g. (0, 90, 0) -> along X).
func _rod(length: float, radius: float, pos: Vector3, mat: Material, parent: Node3D, rot_deg := Vector3.ZERO, edge := -1.0) -> MeshInstance3D:
	var mi := MeshInstance3D.new()
	mi.mesh = _rcyl_mesh(radius, length, minf(radius * 0.9, length * 0.45) if edge < 0.0 else edge)
	mi.material_override = mat
	mi.position = pos
	mi.rotation_degrees = rot_deg
	parent.add_child(mi)
	return mi


## Paint gun, grip point at the origin, nozzle pointing down.
func _gun_model(parent: Node3D) -> void:
	_box(Vector3(0.16, 0.34, 0.16), Vector3(0, 0.02, 0), _mat(Color(0.25, 0.27, 0.3), 1.0, 0.4), parent)
	_sphere(0.13, Vector3(0, 0.26, 0), _mat(ITEM_BLUE.lightened(0.25), 1.0, 0.2), parent)       # paint cup
	_cyl_in(0.05, 0.14, Vector3(0, -0.2, 0), _mat(METAL, 1.0, 0.5), parent)                    # nozzle


func _cyl_in(r: float, h: float, pos: Vector3, mat: Material, parent: Node3D) -> MeshInstance3D:
	var mi := MeshInstance3D.new()
	var m := CylinderMesh.new()
	m.top_radius = r
	m.bottom_radius = r * 0.5
	m.height = h
	mi.mesh = m
	mi.material_override = mat
	mi.position = pos
	parent.add_child(mi)
	return mi


func _build_cell() -> void:
	var steel := _mat(METAL, 1.0, 0.5)
	# floor, yellow frame, store area, transport and bin
	_box(Vector3(10.4, 0.1, 8.4), Vector3(-0.1, -0.06, 1.6), _mat(FLOOR), self)
	_box(Vector3(1.4, 0.12, 2.4), Vector3(STORE_X - 0.1, 0.0, 0.0), _mat(FLOOR_DARK), self)               # store
	_box(Vector3(0.9, BELT_TOP, 0.9), Vector3(STORE_X, BELT_TOP / 2.0, 0.0), _mat(BIN, 1.0, 0.2), self)  # store pedestal
	var yel := _mat(Color(0.9, 0.85, 0.05))
	_fence(-3.45, 5.1, -2.55, 5.75, yel)                                                          # safety fence around the cell
	# conveyor like in the transport simulation: belt with metal side frames, legs, moving stripes, motor
	var bl := BELT_LEN
	var x0 := BELT_X0
	var cx := x0 + bl / 2.0
	_box(Vector3(bl, 0.08, 0.9), Vector3(cx, BELT_TOP - 0.04, CONV_Z), _mat(BELT), self)
	for sz in [-1.0, 1.0]:
		_box(Vector3(bl, 0.1, 0.05), Vector3(cx, BELT_TOP + 0.01, CONV_Z + float(sz) * 0.475), steel, self)
	var leg_h := BELT_TOP - 0.07
	for lx in [x0 + 0.4, cx, x0 + bl - 0.4]:
		for sz in [-0.4, 0.4]:
			_cyl(0.04, leg_h, Vector3(float(lx), -0.01 + leg_h / 2.0, CONV_Z + float(sz)), steel)
	var pitch := 0.49
	for i in int(bl / pitch):
		stripes.append(_box(Vector3(0.05, 0.012, 0.8), Vector3(x0 + pitch * float(i), BELT_TOP + 0.006, CONV_Z), _mat(Color(0.4, 0.42, 0.46)), self))
	# green bin below the belt end: open box (the delivered items roll into it)
	var bmat := _mat(BIN, 1.0, 0.1)
	_box(Vector3(1.37, 0.03, 1.5), Vector3(4.315, 0.015, CONV_Z), bmat, self)
	_box(Vector3(0.04, 0.4, 1.5), Vector3(3.65, 0.2, CONV_Z), bmat, self)
	_box(Vector3(0.04, 0.4, 1.5), Vector3(4.98, 0.2, CONV_Z), bmat, self)
	for sz in [-1.0, 1.0]:
		_box(Vector3(1.37, 0.4, 0.04), Vector3(4.315, 0.2, CONV_Z + float(sz) * 0.75), bmat, self)
	_label3d("Transport  (R_YH11 / R_XGH11)", Vector3(2.0, 1.0, CONV_Z + 0.9), 26)
	_label3d("Store", Vector3(STORE_X, 0.22, -0.8), 28)                                              # at the base of the store pedestal
	# dedicated work position: yellow marking on the belt + gate frame (like the detector gate in the transport simulation)
	for sx in [-1.0, 1.0]:
		_box(Vector3(0.04, 0.012, 0.84), Vector3(float(sx) * 0.42, BELT_TOP + 0.01, CONV_Z), yel, self)
		_box(Vector3(0.88, 0.012, 0.04), Vector3(0.0, BELT_TOP + 0.01, CONV_Z + float(sx) * 0.42), yel, self)
	for sz in [-1.0, 1.0]:
		_box(Vector3(0.09, 1.1 + BELT_TOP, 0.09), Vector3(1.0, (1.1 + BELT_TOP) / 2.0 - 0.01, CONV_Z + float(sz) * 0.62), steel, self)
	_box(Vector3(0.09, 0.09, 1.33), Vector3(1.0, BELT_TOP + 1.1, CONV_Z), steel, self)
	_label3d("Work position", Vector3(1.0, BELT_TOP + 1.5, CONV_Z), 26)
	# conveyor motor (rounded housing, cooling fins at the non-drive end, shaft into the side frame), beside the belt start
	var mpos := Vector3(-0.2, BELT_TOP + 0.01, CONV_Z + 0.895)       # shaft axis at the height of the side frame, tip inside the frame
	var mbody := _add_motor(mpos, Vector3(0, 0, -1), 3.0)
	motor_mat = _mat(METAL, 1.0, 0.5)
	mbody.material_override = motor_mat
	_led_at("c_m", self, mpos + Vector3(0.0, 0.07 * 3.0 + 0.018, -0.096), 0.05)
	_led_at("m", self, mpos + Vector3(0.0, 0.07 * 3.0 + 0.018, 0.096), 0.05)
	_caption("Motor M1", self, mpos + Vector3(0, 0.55, 0), 26)
	# tool rack on the arc: gripper and paint gun parked on two pedestals
	for sl in [[GRIP_SLOT, "Gripper", RACK_Y + 0.14], [GUN_SLOT, "Paint gun", RACK_Y - 0.28]]:     # pedestal top = underside of the parked tool
		var sv: Vector2 = sl[0]
		var ph := float(sl[2])
		var pp := _polar(sv.x, sv.y, 0.0)
		_cyl(0.32, ph, Vector3(pp.x, ph / 2.0, pp.z), _mat(Color(0.35, 0.37, 0.42), 1.0, 0.3))
		var lp := _polar(sv.x, sv.y + 0.6, 0.22)                                                     # at the base of the pedestal, away from the robot
		_label3d(str(sl[1]), lp, 26)
	var gp := _polar(GRIP_SLOT.x, GRIP_SLOT.y, RACK_Y)
	park_gripper.position = gp
	park_gripper.rotation.y = deg_to_rad(GRIP_SLOT.x) + PI
	add_child(park_gripper)
	_gripper_model(park_gripper, steel)
	rack_gun.position = _polar(GUN_SLOT.x, GUN_SLOT.y, RACK_Y)
	add_child(rack_gun)
	_gun_model(rack_gun)
	park_gripper.visible = false
	# robot base and turntable
	var base := _superellipsoid(0.88, 0.88, 0.25, 0.28, 0.28)
	_blob(base, Vector3(0, 0.25, 0), _mat(ORANGE, 1.0, 0.1), self)
	_cyl(0.6, 0.06, Vector3(0, 0.52, 0), _mat(ORANGE_DARK), Vector3.ZERO)
	_cyl(0.12, 0.08, Vector3(0, 0.55, 0), steel)
	state_label = _label3d("", Vector3(0, 2.4, 0), 40)
	# 6-axis arm (KUKA style): A1 turret = arm_pivot (rotates about the vertical axis), A2 shoulder, A3 elbow,
	# A4 forearm roll, A5 wrist pitch, A6 flange roll; the tool points down.  Motion = inverse kinematics of the
	# model's rotation / extension, the wrist keeps the tool vertical.
	arm_pivot.position = Vector3(0, PIVOT_Y, 0)
	add_child(arm_pivot)
	var org := _mat(ORANGE, 1.0, 0.1)
	var orgd := _mat(ORANGE_DARK, 1.0, 0.2)
	var blk := _mat(Color(0.18, 0.18, 0.2), 1.0, 0.3)
	_sq_rod(Vector3(0.8, 0.8, 0.8), Vector3(0.0, 0.2, 0.0), org, arm_pivot)                          # turret: cube with rounded edges
	_box(Vector3(0.5, 0.5, 0.6), Vector3(-0.45, 0.2, 0.0), orgd, arm_pivot)                       # counterweight
	arm_pivot.add_child(shoulder)
	shoulder.position = SHOULDER
	_rod(0.4, 0.2, Vector3.ZERO, orgd, shoulder, Vector3.ZERO, 0.05)                                                    # A2 joint (rounded cylinder, axis Z)
	_sq_rod(Vector3(L1, 0.26, 0.26), Vector3(L1 / 2.0, 0.0, 0.0), org, shoulder)                   # upper arm: square profile, joint to joint
	shoulder.add_child(elbow)
	elbow.position = Vector3(L1, 0.0, 0.0)
	_rod(0.36, 0.17, Vector3.ZERO, orgd, elbow, Vector3.ZERO, 0.05)                                                     # A3 joint
	_sq_rod(Vector3(L2, 0.22, 0.22), Vector3(L2 / 2.0, 0.0, 0.0), org, elbow)                      # forearm
	elbow.add_child(a4_part)                                                                       # A4: roll joint (collar) on the forearm
	a4_part.position = Vector3(L2 - 0.5, 0.0, 0.0)
	_rod(0.28, 0.17, Vector3.ZERO, blk, a4_part, Vector3(0, 90, 0))
	elbow.add_child(wrist)
	wrist.position = Vector3(L2, 0.0, 0.0)
	_rod(0.3, 0.14, Vector3.ZERO, orgd, wrist, Vector3.ZERO, 0.05)                                                      # A5 joint
	_sq_rod(Vector3(0.28, 0.1, 0.1), Vector3(0.14, 0.0, 0.0), steel, wrist)                        # tool tube to the gripper rod
	wrist.add_child(a6_part)                                                                       # A6: flange roll joint (disc on the tube)
	a6_part.position = Vector3(0.2, 0.0, 0.0)
	_rod(0.06, 0.11, Vector3.ZERO, blk, a6_part, Vector3(0, 90, 0))
	# tool at the grip point (item centre), pointing down: gripper or paint gun (tool change while processing)
	arm_pivot.add_child(grip_node)
	grip_node.add_child(gripper_vis)
	var jaws := _gripper_model(gripper_vis, steel)
	jaw_a = jaws[0]
	jaw_b = jaws[1]
	grip_node.add_child(tool_gun)
	_gun_model(tool_gun)
	tool_gun.visible = false
	# actuator LEDs on the gripper: commands (R_YH01 / R_YL01), feedbacks (R_XGH01 / R_XGL01)
	_led_at("c_gh", gripper_vis, Vector3(0, 0.37, -0.45))
	_led_at("c_gl", gripper_vis, Vector3(0, 0.37, -0.15))
	_led_at("gh", gripper_vis, Vector3(0, 0.37, 0.15))
	_led_at("gl", gripper_vis, Vector3(0, 0.37, 0.45))
	_caption("Gripper", gripper_vis, Vector3(0, 0.75, 0))
	carried_item = _make_item()
	remove_child(carried_item)
	grip_node.add_child(carried_item)
	carried_item.position = Vector3(0, -0.28, 0)                   # item centre 0.04 below the grip point: jaws hold its top edge
	store_item = _make_item()
	store_item.position = Vector3(STORE_X, BELT_TOP, 0.0)
	# paint spray (cone from the nozzle to the item)
	var bm := CylinderMesh.new()
	bm.top_radius = 0.22
	bm.bottom_radius = 0.015
	bm.height = 1.0
	beam.mesh = bm
	beam_mat = _mat(ITEM_BLUE.lightened(0.35), 0.45)
	beam_mat.emission_enabled = true
	beam_mat.emission = ITEM_BLUE.lightened(0.35)
	beam.material_override = beam_mat
	beam.visible = false
	arm_pivot.add_child(beam)
	# holder: built like the gripper (round rod + two jaws sliding in it) but lying on its side: the rod runs across the belt
	# just beyond the downstream end of the item at the work position, the jaws point horizontally at the item
	var holder := Node3D.new()
	holder.position = Vector3(-0.4, BELT_TOP + 0.24, CONV_Z)
	add_child(holder)
	var holder_vis := Node3D.new()
	holder_vis.position = Vector3(0.27, 0.0, 0.0)
	holder_vis.rotation.z = PI / 2.0                                   # jaws (down in the gripper) now point to +X, at the item
	holder.add_child(holder_vis)
	var hj := _gripper_model(holder_vis, steel, 2.5)                   # jaws 2.5 x longer
	clamp_a = hj[0]
	clamp_b = hj[1]
	_label3d("Holder  (R_YH02 / R_YL02)", Vector3(-0.3, BELT_TOP + 1.0, CONV_Z - 1.0), 26)
	# holder LEDs on the rod: commands (R_YH02 / R_YL02), feedbacks (R_XGH02 / R_XGL02)
	for li in 4:
		var kk: String = ["c_hh", "c_hl", "hh", "hl"][li]
		_led_at(kk, holder, Vector3(0.0, 0.1, -0.45 + 0.3 * float(li)), 0.05)
	# item pool for the transport (slots 1..10)
	for i in 10:
		var it := _make_item()
		it.visible = false
		item_nodes.append(it)


func _button(parent: Control, text: String, fn: Callable) -> void:
	var b := Button.new()
	b.text = text
	b.pressed.connect(fn)
	parent.add_child(b)






func _heading(parent: Control, text: String) -> void:
	var l := Label.new()
	l.text = text
	l.add_theme_color_override("font_color", Color(0.75, 0.85, 1.0))
	parent.add_child(l)






func _spin(parent: Control, text: String, lo: float, hi: float, step: float, key: String, init := 0.0) -> void:
	var row := HBoxContainer.new()
	var l := Label.new()
	l.text = text
	l.custom_minimum_size = Vector2(230, 0)
	var sb := SpinBox.new()
	sb.min_value = lo
	sb.max_value = hi
	sb.step = step
	sb.value = init
	sb.value_changed.connect(func(_v: float) -> void: _send_ui())
	row.add_child(l)
	row.add_child(sb)
	parent.add_child(row)
	controls[key] = sb






func _check(parent: Control, text: String, key: String) -> void:
	var cb := CheckBox.new()
	cb.text = text
	cb.toggled.connect(func(_on: bool) -> void: _send_ui())
	parent.add_child(cb)
	controls[key] = cb



# ---------------------------------------------------------------------- panel
## One tab of the panel: a scroll container (the tab title is its name) with a vertical box for the controls
func _tab(tabs: TabContainer, title: String) -> VBoxContainer:
	var scroll := ScrollContainer.new()
	scroll.name = title
	scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	tabs.add_child(scroll)
	var box := VBoxContainer.new()
	box.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	scroll.add_child(box)
	return box


func _build_panel(layer: CanvasLayer) -> void:
	panel.anchor_left = 1.0
	panel.anchor_right = 1.0
	panel.anchor_bottom = 1.0
	panel.offset_left = -400
	panel.offset_right = -10
	panel.offset_top = 10
	panel.offset_bottom = -10
	panel.grow_horizontal = Control.GROW_DIRECTION_BEGIN
	panel.visible = false
	_style_panel()
	layer.add_child(panel)
	var tabs := TabContainer.new()
	tabs.add_theme_stylebox_override("panel", StyleBoxEmpty.new())
	panel.add_child(tabs)
	var box := _tab(tabs, "Robot")
	_heading(box, "Robot")
	_spin(box, "Rotation time [s]", 1.0, 60.0, 0.5, "rotation_time")
	_spin(box, "Extend / retract time [s]", 1.0, 60.0, 0.5, "extend_time")
	_spin(box, "Processing time [s]", 0.0, 600.0, 0.5, "processing_time")
	_spin(box, "BH01 on-time after gripper closed [s]", 0.0, 30.0, 0.05, "bh01_hold_s")
	_spin(box, "BH02 on-time after rotating away [s]", 0.0, 30.0, 0.05, "bh02_hold_s")
	_spin(box, "BH02: rotation margin from store [deg]", 5.0, 80.0, 1.0, "store_clear_deg")
	_button(box, "Reset simulation", func() -> void:
		reset_seq += 1
		_send_ui())
	box = _tab(tabs, "Gripper")
	_heading(box, "Gripper (R_YH01 / R_YL01)")
	_spin(box, "Action delay low [s]", 0.0, 30.0, 0.05, "gripper_ad_low")
	_spin(box, "Transit delay high [s]", 0.05, 60.0, 0.05, "gripper_t_high")
	_spin(box, "Action delay high [s]", 0.0, 30.0, 0.05, "gripper_ad_high")
	_spin(box, "Transit delay low [s]", 0.05, 60.0, 0.05, "gripper_t_low")
	_check(box, "Safeguard High (FSH01)", "fsh01")
	_check(box, "Safeguard Low (FSL01)", "fsl01")
	_check(box, "Force feedbacks true (FH01)", "fh01")
	_check(box, "Force feedbacks false (FL01)", "fl01")
	box = _tab(tabs, "Holder")
	_heading(box, "Holder (R_YH02 / R_YL02)")
	_spin(box, "Action delay low [s]", 0.0, 30.0, 0.05, "holder_ad_low")
	_spin(box, "Transit delay high [s]", 0.05, 60.0, 0.05, "holder_t_high")
	_spin(box, "Action delay high [s]", 0.0, 30.0, 0.05, "holder_ad_high")
	_spin(box, "Transit delay low [s]", 0.05, 60.0, 0.05, "holder_t_low")
	_check(box, "Safeguard High (FSH02)", "fsh02")
	_check(box, "Safeguard Low (FSL02)", "fsl02")
	_check(box, "Force feedbacks true (FH02)", "fh02")
	_check(box, "Force feedbacks false (FL02)", "fl02")
	box = _tab(tabs, "Transport")
	_heading(box, "Transport (R_YH11 / R_XGH11)")
	_spin(box, "Motor start delay [s]", 0.0, 10.0, 0.05, "motor_start_delay")
	_spin(box, "Motor stop delay [s]", 0.0, 10.0, 0.05, "motor_stop_delay")
	_spin(box, "Animation trigger [s per tick]", 0.005, 1.0, 0.005, "anim_trigger")
	_spin(box, "Ticks per item", 10.0, 200.0, 1.0, "ticks_per_item")
	_spin(box, "Item spacing [ticks]", 0.0, 100.0, 1.0, "item_spacing_ticks")
	_check(box, "Force stop motor (FSL11)", "fsl11")
	_button(box, "Clear transport", func() -> void:
		clear_transport_seq += 1
		_send_ui())


func _fill_ui(p: Dictionary) -> void:
	for k in p:
		if controls.has(k):
			var c = controls[k]
			if c is SpinBox:
				c.set_value_no_signal(float(p[k]))
			elif c is CheckBox:
				c.set_pressed_no_signal(bool(p[k]))
	panel.visible = true
	ui_ready = true


func _send_ui() -> void:
	if not ui_ready or sim_host == "":
		return
	var d := {"reset_seq": reset_seq, "clear_transport_seq": clear_transport_seq}
	for k in controls:
		var c = controls[k]
		d[k] = c.value if c is SpinBox else c.button_pressed
	cmd.put_packet(JSON.stringify(d).to_utf8_buffer())


# -------------------------------------------------------------------- update
func _argb(c: int) -> Color:
	return Color8((c >> 16) & 255, (c >> 8) & 255, c & 255)


## While the robot processes it changes tools, paints the item and changes back (visual only: the model just times
## the processing).  Keyframes: share of the processing time, turret angle (deg), grip point radius, height.
const PAINT_KF := [
	[0.00, 90.0, 2.65, 1.25], [0.07, 36.0, 3.6, 1.15], [0.10, 36.0, 3.6, 0.84], [0.13, 36.0, 3.6, 1.15],
	[0.18, 50.0, 3.6, 1.15], [0.21, 50.0, 3.6, 0.84], [0.24, 50.0, 3.6, 1.15], [0.32, 90.0, 3.3, 1.45],
	[0.36, 86.0, 3.55, 1.45], [0.46, 94.0, 3.55, 1.45], [0.56, 94.0, 3.95, 1.45], [0.66, 86.0, 3.95, 1.45],
	[0.70, 90.0, 3.3, 1.45], [0.78, 50.0, 3.6, 1.15], [0.81, 50.0, 3.6, 0.84], [0.84, 50.0, 3.6, 1.15],
	[0.89, 36.0, 3.6, 1.15], [0.92, 36.0, 3.6, 0.84], [0.95, 36.0, 3.6, 1.15], [1.00, 90.0, 2.65, 1.25]]
const GRIPPER_PARK_F := 0.10            # gripper put on the rack
const GUN_PICK_F := 0.21                # paint gun taken
const GUN_BACK_F := 0.81                # paint gun put back
const GRIPPER_BACK_F := 0.92            # gripper taken again


func _paint_pose(f: float) -> Vector3:
	for i in PAINT_KF.size() - 1:
		var a: Array = PAINT_KF[i]
		var b: Array = PAINT_KF[i + 1]
		if f <= float(b[0]):
			var t := clampf((f - float(a[0])) / maxf(float(b[0]) - float(a[0]), 0.0001), 0.0, 1.0)
			var e := t * t * (3.0 - 2.0 * t)
			return Vector3(lerpf(float(a[1]), float(b[1]), e), lerpf(float(a[2]), float(b[2]), e), lerpf(float(a[3]), float(b[3]), e))
	var l: Array = PAINT_KF[PAINT_KF.size() - 1]
	return Vector3(float(l[1]), float(l[2]), float(l[3]))


## Thin wire-mesh texture for the fence fabric (grid lines on a transparent ground, 8 cm cells).
func _fabric_material() -> StandardMaterial3D:
	var img := Image.create(32, 32, true, Image.FORMAT_RGBA8)
	img.fill(Color(0, 0, 0, 0))
	for i in 32:
		for k in 3:
			img.set_pixel(i, k, Color(0.6, 0.62, 0.66, 1.0))
			img.set_pixel(k, i, Color(0.6, 0.62, 0.66, 1.0))
	img.generate_mipmaps()
	var m := StandardMaterial3D.new()
	m.albedo_texture = ImageTexture.create_from_image(img)
	m.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA_SCISSOR
	m.alpha_scissor_threshold = 0.08
	m.cull_mode = BaseMaterial3D.CULL_DISABLED
	m.texture_filter = BaseMaterial3D.TEXTURE_FILTER_LINEAR_WITH_MIPMAPS
	m.metallic = 0.6
	m.roughness = 0.5
	return m


## One fabric panel (thin wire mesh) centred at `c`, size (width along the fence, height); `along_x` = fence runs along X.
func _fabric(width: float, height: float, c: Vector3, along_x: bool, fab: StandardMaterial3D) -> void:
	var mi := MeshInstance3D.new()
	var q := QuadMesh.new()
	q.size = Vector2(width, height)
	mi.mesh = q
	var m := fab.duplicate() as StandardMaterial3D
	m.uv1_scale = Vector3(width / 0.08, height / 0.08, 1.0)
	mi.material_override = m
	mi.position = c
	if not along_x:
		mi.rotation.y = PI / 2.0
	add_child(mi)


## Safety fence along the rectangle: yellow posts and rails, thin wire-mesh fabric between them, a personnel gate on the
## south side and an opening on the east side (pickup of the treated items from the bin).
func _fence(x0: float, x1: float, z0: float, z1: float, yel: Material) -> void:
	var fab := _fabric_material()
	var h := 1.4
	var gate_mat := _mat(Color(0.78, 0.62, 0.05), 1.0, 0.1)
	var sides := [[Vector3(x0, 0, z0), Vector3(x1, 0, z0)], [Vector3(x1, 0, z0), Vector3(x1, 0, z1)],
		[Vector3(x1, 0, z1), Vector3(x0, 0, z1)], [Vector3(x0, 0, z1), Vector3(x0, 0, z0)]]
	# cuts per side: [centre along the side (m from its start), width, kind]
	var cuts := {0: [[-1.5 - x0, 1.2, "gate"]], 1: [[CONV_Z - z0, 1.9, "entry"]], 3: [[z1, 1.9, "feed"]]}
	for si in 4:
		var pa: Vector3 = sides[si][0]
		var pb: Vector3 = sides[si][1]
		var total := pa.distance_to(pb)
		var dirv := (pb - pa) / total
		var along_x := absf(dirv.x) > absf(dirv.z)
		var spans: Array = []
		var cur := 0.0
		for cu in cuts.get(si, []):
			var cc := float(cu[0])
			var cw := float(cu[1])
			spans.append([cur, cc - cw / 2.0])
			cur = cc + cw / 2.0
			var gp := pa + dirv * cc
			if str(cu[2]) == "gate":
				# door leaf (closed): frame, fabric, handle and safety switch
				var dw := cw - 0.1
				_fabric(dw - 0.1, h - 0.4, gp + Vector3(0, 0.15 + (h - 0.4) / 2.0 + 0.05, 0), along_x, fab)
				for ry in [0.15, h - 0.02]:
					_box(Vector3(dw, 0.06, 0.05) if along_x else Vector3(0.05, 0.06, dw), gp + Vector3(0, float(ry), 0), gate_mat, self)
				for e in [-1.0, 1.0]:
					var ep := gp + dirv * (float(e) * (dw / 2.0 - 0.03))
					_box(Vector3(0.06, h - 0.1, 0.06), ep + Vector3(0, h / 2.0 + 0.0, 0), gate_mat, self)
				var side_n := Vector3(0, 0, 1) if along_x else Vector3(1, 0, 0)
				_box(Vector3(0.04, 0.14, 0.04) + Vector3(0.0, 0.0, 0.0), gp + dirv * (dw / 2.0 - 0.14) + side_n * 0.08 + Vector3(0, 0.95, 0), _mat(Color(0.7, 0.7, 0.72), 1.0, 0.6), self)   # handle
				_box(Vector3(0.12, 0.18, 0.08), pa + dirv * (cc - cw / 2.0) + side_n * 0.08 + Vector3(0, 1.05, 0), _mat(Color(0.8, 0.1, 0.1)), self)    # safety switch
				_label3d("Gate", gp + Vector3(0, h + 0.3, 0), 24)
			elif str(cu[2]) == "feed":
				_label3d("Feed  (untreated items)", gp + Vector3(0, h + 0.3, 0), 24)
			else:
				_label3d("Pickup  (treated items)", gp + Vector3(0, h + 0.3, 0), 24)
		spans.append([cur, total])
		for sp in spans:
			var sa := float(sp[0])
			var sb := float(sp[1])
			if sb - sa < 0.05:
				continue
			var n := int(ceil((sb - sa) / 1.3))
			var seg := (sb - sa) / float(n)
			for i in n:
				var c := pa + dirv * (sa + seg * (float(i) + 0.5))
				_fabric(seg - 0.08, h - 0.3, c + Vector3(0, 0.15 + (h - 0.3) / 2.0, 0), along_x, fab)
				for ry in [0.15, h - 0.02]:
					_box(Vector3(seg, 0.05, 0.05) if along_x else Vector3(0.05, 0.05, seg), c + Vector3(0, float(ry), 0), yel, self)
			for i in n + 1:
				_box(Vector3(0.08, h, 0.08), pa + dirv * (sa + seg * float(i)) + Vector3(0, h / 2.0, 0), yel, self)


func _clear_bin() -> void:
	for n in bin_items:
		if n != null:
			(n as Node3D).queue_free()
	bin_items = [null, null, null, null]
	falls.clear()


func _spawn_fall() -> void:
	var idx := fall_count % 4
	fall_count += 1
	if bin_items[idx] != null:
		(bin_items[idx] as Node3D).queue_free()
		for f in falls:
			if f["n"] == bin_items[idx]:
				falls.erase(f)
				break
	var nd := _make_item()
	((nd.get_meta("mat")) as StandardMaterial3D).albedo_color = ITEM_BLUE
	bin_items[idx] = nd
	var sl: Vector2 = BIN_SLOTS[idx]
	falls.append({"n": nd, "t": 0.0, "to": Vector3(sl.x, 0.27, CONV_Z + sl.y)})


func _update_falls(delta: float) -> void:
	for f in falls.duplicate():
		f["t"] = float(f["t"]) + delta
		var u := clampf(float(f["t"]) / 0.55, 0.0, 1.0)
		var to: Vector3 = f["to"]
		var a := -PI * u                                           # rolls over the edge, half a turn: lands upright again
		var c := Vector3(lerpf(BELT_X0 + BELT_LEN, to.x, u), lerpf(BELT_TOP + ITEM_H / 2.0, to.y, u * u), lerpf(CONV_Z, to.z, u))
		var nd: Node3D = f["n"]
		nd.rotation.z = a
		nd.position = c - Vector3(0.0, ITEM_H / 2.0, 0.0).rotated(Vector3(0, 0, 1), a)
		if u >= 1.0:
			falls.erase(f)


## Two-link inverse kinematics in the arm plane (elbow up).  (wx, wy) = wrist centre relative to the shoulder axis.
## The wrist joint A5 keeps the tool pointing straight down.
func _arm_ik(wx: float, wy: float) -> void:
	var d := clampf(sqrt(wx * wx + wy * wy), 0.3, L1 + L2 - 0.002)
	var ang := atan2(wy, wx)
	var c2 := clampf((d * d - L1 * L1 - L2 * L2) / (2.0 * L1 * L2), -1.0, 1.0)
	var a2 := -acos(c2)
	var a1 := ang - atan2(L2 * sin(a2), L1 + L2 * cos(a2))
	var a3 := -PI / 2.0 - a1 - a2
	shoulder.rotation.z = a1
	elbow.rotation.z = a2
	wrist.rotation.z = a3
	a4_part.rotation.x = 0.0
	a6_part.rotation.x = 0.0


func _process(delta: float) -> void:
	_camera_keys(delta)
	while udp.get_available_packet_count() > 0:
		var pkt := udp.get_packet()
		var ip := udp.get_packet_ip()
		var parsed = JSON.parse_string(pkt.get_string_from_utf8())
		if parsed is Dictionary:
			msg = parsed
			last_rx_ms = Time.get_ticks_msec()
			if ip != sim_host:
				sim_host = ip
				cmd.close()
				cmd.set_dest_address(sim_host, cmd_port)
			if not ui_ready and msg.has("params"):
				_fill_ui(msg["params"])

	var live := Time.get_ticks_msec() - last_rx_ms < 1000
	if msg.is_empty() or not live:
		hud.text = "Waiting for simulator on UDP port %d ..." % port
		panel.visible = false
		ui_ready = false
		return

	send_timer += delta
	if send_timer > 0.2:
		send_timer = 0.0
		_send_ui()

	var state := int(msg["state"])
	var rot := float(msg["rot"])
	var ext := float(msg["ext"])
	var out: Dictionary = msg.get("out", {})
	var cmdd: Dictionary = msg.get("cmd", {})
	var prm: Dictionary = msg.get("params", {})
	var has_item := bool(msg.get("has_item", false))
	var gpos := float(msg["gripper"])
	var hpos := float(msg["holder"])
	# pose from the model: turret direction 0 deg = -X (store), 90 deg = +Z (transport); the grip point (item centre) is at
	# radius r + ITEM_OFF, high while travelling and low at the pickup / drop position (extension near 100 %)
	var r := R0 + ext / 100.0 * (R_MAX - R0)
	var pose_rot := rot
	var tool_r := r + ITEM_OFF
	var tool_y := lerpf(TOOL_HIGH, TOOL_LOW, smoothstep(70.0, 100.0, ext))
	var paint_p := 1.0 if state > 10 else 0.0                      # paint progress of the item in the holder
	var spraying := false
	var gun_on := false
	var gripper_off := false
	if state == 10:                                                # processing: tool change, paint, tool change back
		var ptime := maxf(float(prm.get("processing_time", 10.0)), 0.1)
		var f := clampf(float(msg.get("t_state", 0.0)) * 60.0 / ptime, 0.0, 1.0)
		var pz := _paint_pose(f)
		pose_rot = pz.x
		tool_r = pz.y
		tool_y = pz.z
		paint_p = clampf((f - PAINT_S) / (PAINT_E - PAINT_S), 0.0, 1.0)
		spraying = f >= PAINT_S and f <= PAINT_E
		gun_on = f >= GUN_PICK_F and f < GUN_BACK_F
		gripper_off = f >= GRIPPER_PARK_F and f < GRIPPER_BACK_F
	arm_pivot.rotation.y = deg_to_rad(pose_rot) + PI
	grip_node.position = Vector3(tool_r, tool_y - PIVOT_Y, 0.0)
	_arm_ik(tool_r - SHOULDER.x, tool_y - PIVOT_Y + LW - SHOULDER.y)
	gripper_vis.visible = not gripper_off
	park_gripper.visible = gripper_off
	tool_gun.visible = gun_on
	rack_gun.visible = not gun_on
	var hg := 0.5 - 0.19 * gpos
	jaw_a.position.z = hg
	jaw_b.position.z = -hg
	carried_item.visible = has_item
	((carried_item.get_meta("mat")) as StandardMaterial3D).albedo_color = ITEM_GREY
	var item_ready := (int(cmdd.get("YR", 0)) == 1 or state in [1, 2, 3]) and not has_item
	store_item.visible = item_ready
	((store_item.get_meta("mat")) as StandardMaterial3D).albedo_color = ITEM_GREY
	# holder clamp jaws across the belt (closed = High)
	var ch := 0.5 - 0.15 * hpos
	clamp_a.position.z = ch
	clamp_b.position.z = -ch
	# paint spray: cone from the gun nozzle to the item in the holder
	beam.visible = spraying
	if spraying:
		var p0 := grip_node.position + Vector3(0.0, -0.33, 0.0)
		var p1 := arm_pivot.to_local(Vector3(0.0, BELT_TOP + ITEM_H, CONV_Z))
		var dv := p1 - p0
		var blen := maxf(0.1, dv.length())
		var yv := dv / blen
		var xv := yv.cross(Vector3(0, 0, 1))
		if xv.length() < 0.01:
			xv = Vector3(1, 0, 0)
		xv = xv.normalized()
		var zv := xv.cross(yv)
		beam.transform = Transform3D(Basis(xv, yv * blen, zv), (p0 + p1) / 2.0)
		beam_mat.emission_energy_multiplier = 1.0 + 0.8 * sin(Time.get_ticks_msec() * 0.03)
	# belt stripes move while the transport motor runs (1 tick = 1 cm per anim_trigger)
	if bool(out.get("XGH11", false)):
		stripe_off = fposmod(stripe_off + 0.01 / maxf(float(prm.get("anim_trigger", 0.03)), 0.005) * delta, 0.49)
	for i in stripes.size():
		(stripes[i] as MeshInstance3D).position.x = BELT_X0 + fposmod(0.49 * float(i) + stripe_off, 0.49 * float(stripes.size()))
	# transport items: slot nodes follow the item positions (1 tick = 1 cm)
	for n in item_nodes:
		n.visible = false
	var items: Array = msg.get("items", [])
	for it in items:
		var slot := int(it[0]) - 1
		if slot >= 0 and slot < item_nodes.size():
			var nd: Node3D = item_nodes[slot]
			nd.visible = true
			nd.position = Vector3(float(it[1]) * 0.01, BELT_TOP, CONV_Z)
			var col := ITEM_BLUE
			if float(it[1]) < 40.0:                                    # still at the work position: grey until it is painted
				col = ITEM_GREY.lerp(ITEM_BLUE, paint_p)
			((nd.get_meta("mat")) as StandardMaterial3D).albedo_color = col
	# delivered items roll off the belt end into the green bin
	var dl := int(msg.get("delivered", 0))
	if last_delivered < 0 or dl < last_delivered:
		_clear_bin()
	elif dl > last_delivered:
		for n in mini(dl - last_delivered, 4):
			_spawn_fall()
	last_delivered = dl
	_update_falls(delta)
	# actuator LEDs: commands (PLC -> robot) and feedbacks (robot -> PLC) at the gripper, holder and conveyor motor
	_set_led("c_gh", bool(cmdd.get("YH01", false)), LED_HIGH)
	_set_led("c_gl", bool(cmdd.get("YL01", false)), LED_LOW)
	_set_led("gh", bool(out.get("XGH01", false)), LED_HIGH)
	_set_led("gl", bool(out.get("XGL01", false)), LED_LOW)
	_set_led("c_hh", bool(cmdd.get("YH02", false)), LED_HIGH)
	_set_led("c_hl", bool(cmdd.get("YL02", false)), LED_LOW)
	_set_led("hh", bool(out.get("XGH02", false)), LED_HIGH)
	_set_led("hl", bool(out.get("XGL02", false)), LED_LOW)
	_set_led("c_m", bool(cmdd.get("YH11", false)), LED_HIGH)
	_set_led("m", bool(out.get("XGH11", false)), LED_HIGH)
	motor_mat.albedo_color = Color(0.25, 0.7, 0.3) if bool(out.get("XGH11", false)) else METAL
	state_label.text = "%d  %s" % [state, str(msg.get("state_name", ""))]

	var yr := int(cmdd.get("YR", 0))
	var xr := int(out.get("XR", 0))
	var src := "PLC" if bool(msg.get("plc", false)) else "no PLC - the robot waits at the ready position"
	hud.text = "Robot state %d: %s    time in state %.2f min\nrobot -> PLC  R_XR = %d  (%s)      PLC -> robot  R_YR = %d  (%s)      [%s]\nrotation %.1f deg   extension %.1f %%    gripper %s   holder %s   transport motor %s\nBH01 (gripped) %s   BH02 (cleared store) %s      items on transport %d   delivered %d   cycles %d   first position %s    OPC UA clients: %d" % [
		state, str(msg.get("state_name", "")), float(msg.get("t_state", 0.0)), xr, XR_NAMES.get(xr, "?"), yr, YR_NAMES.get(yr, "?"), src,
		rot, ext, "H" if bool(out.get("XGH01", false)) else ("L" if bool(out.get("XGL01", false)) else "moving"),
		"H" if bool(out.get("XGH02", false)) else ("L" if bool(out.get("XGL02", false)) else "moving"), "running" if bool(out.get("XGH11", false)) else "off",
		"1" if bool(out.get("BH01", false)) else "0", "1" if bool(out.get("BH02", false)) else "0",
		items.size(), int(msg.get("delivered", 0)), int(msg.get("cycles", 0)), "free" if bool(msg.get("first_free", true)) else "occupied", int(msg.get("clients", 0))]






func _unhandled_input(ev: InputEvent) -> void:
	if _camera_event(ev):
		return
	if ev is InputEventMouseMotion and (ev.button_mask & MOUSE_BUTTON_MASK_LEFT):
		yaw -= ev.relative.x * 0.005
		pitch = clampf(pitch + ev.relative.y * 0.005, -0.2, 1.5)
		_update_camera()
	elif ev is InputEventMouseButton and ev.pressed:
		if ev.button_index == MOUSE_BUTTON_WHEEL_UP:
			dist = maxf(CAM_DIST_MIN, dist * 0.92)
			_update_camera()
		elif ev.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			dist = minf(CAM_DIST_MAX, dist * 1.08)
			_update_camera()






func _update_camera() -> void:
	var p := target + Vector3(sin(yaw) * cos(pitch), sin(pitch), cos(yaw) * cos(pitch)) * dist
	cam.look_at_from_position(p, target, Vector3.UP)


# ------------------------------------------------------- camera: keyboard + middle mouse
## Arrow keys pan the view (the scene moves in the arrow's direction), Shift+arrows orbit, +/- (or PageUp/Down)
## zoom, Home resets the view; mouse: left drag orbits, middle drag pans, wheel zooms.
const CAM_PITCH_MIN := -0.2
const CAM_DIST_MIN := 2.0
const CAM_DIST_MAX := 40.0
var keys_armed := {}                # keys whose press reached us (not consumed by a focused UI control)
var home := {}


func _save_home() -> void:
	home = {"yaw": yaw, "pitch": pitch, "dist": dist, "target": target}


func _key_down(k: int) -> bool:
	return bool(keys_armed.get(k, false)) and Input.is_key_pressed(k as Key)


func _camera_keys(delta: float) -> void:
	var dx := 0.0
	var dy := 0.0
	if _key_down(KEY_LEFT):
		dx -= 1.0
	if _key_down(KEY_RIGHT):
		dx += 1.0
	if _key_down(KEY_UP):
		dy -= 1.0
	if _key_down(KEY_DOWN):
		dy += 1.0
	var zoom := 0.0
	if _key_down(KEY_EQUAL) or _key_down(KEY_KP_ADD) or _key_down(KEY_PLUS) or _key_down(KEY_PAGEUP):
		zoom -= 1.0
	if _key_down(KEY_MINUS) or _key_down(KEY_KP_SUBTRACT) or _key_down(KEY_PAGEDOWN):
		zoom += 1.0
	if dx == 0.0 and dy == 0.0 and zoom == 0.0:
		return
	if Input.is_key_pressed(KEY_SHIFT):
		yaw -= dx * 1.5 * delta
		pitch = clampf(pitch + dy * 1.5 * delta, CAM_PITCH_MIN, 1.5)
	else:
		var right := cam.global_transform.basis.x
		var up := cam.global_transform.basis.y
		target += (up * dy - right * dx) * dist * 0.5 * delta
	dist = clampf(dist * exp(zoom * 1.2 * delta), CAM_DIST_MIN, CAM_DIST_MAX)
	_update_camera()


func _pan_drag(rel: Vector2) -> void:
	var k := dist * 0.0015
	target += (cam.global_transform.basis.y * rel.y - cam.global_transform.basis.x * rel.x) * k
	_update_camera()


func _camera_event(ev: InputEvent) -> bool:
	if ev is InputEventKey:
		if ev.pressed:
			keys_armed[ev.keycode] = true
			if ev.keycode == KEY_HOME and not ev.echo and not home.is_empty():
				yaw = home["yaw"]
				pitch = home["pitch"]
				dist = home["dist"]
				target = home["target"]
				_update_camera()
		return true
	if ev is InputEventMouseMotion and (ev.button_mask & MOUSE_BUTTON_MASK_MIDDLE):
		_pan_drag(ev.relative)
		return true
	return false




func _add_help(layer: CanvasLayer) -> void:
	var help := Label.new()
	help.text = "mouse: drag orbit, middle-drag pan, wheel zoom   |   keys: arrows pan, Shift+arrows orbit, +/- zoom, Home reset"
	help.add_theme_font_size_override("font_size", 12)
	help.add_theme_color_override("font_color", Color(0.6, 0.65, 0.75))
	help.anchor_top = 1.0
	help.anchor_bottom = 1.0
	help.offset_left = 12
	help.offset_top = -24
	layer.add_child(help)


## Semi-transparent control panel: the view stays visible behind the controls (also the content area of a tab container)
func _style_panel() -> void:
	var sb := StyleBoxFlat.new()
	sb.bg_color = Color(0.1, 0.11, 0.14, 0.5)
	sb.set_corner_radius_all(6)
	sb.set_content_margin_all(6)
	panel.add_theme_stylebox_override("panel", sb)
