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
const SHOULDER := Vector3(0.25, 0.45, 0.0)   # A2 axis, relative to the turret (arm_pivot)
const L1 := 2.0                     # upper arm
const L2 := 2.0                     # forearm
const LW := 0.55                    # wrist centre -> grip point (tool pointing down)
const TOOL_LOW := 0.3               # grip point height at pickup / drop (item mid-height)
const TOOL_HIGH := 1.0              # grip point height while travelling
const ITEM_OFF := 0.4               # item centre beyond the gripper tip
const CONV_Z := 3.75                # transport centre line = item position at the holder
const STORE_X := -3.75              # item position at the store (pickup)
const BELT_TOP := 0.14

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


func _ready() -> void:
	var args := OS.get_cmdline_user_args()
	for i in args.size():
		if args[i] == "--port" and i + 1 < args.size():
			port = int(args[i + 1])
		elif args[i] == "--cmd-port" and i + 1 < args.size():
			cmd_port = int(args[i + 1])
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
	var m := BoxMesh.new()
	m.size = size
	mi.mesh = m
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
	if item_mesh == null:
		item_mesh = _superellipsoid(0.3, 0.3, 0.15, 0.35, 0.35)
	var root := Node3D.new()
	var mat := _mat(Color(0.25, 0.0, 0.5), 1.0, 0.1)
	root.set_meta("mat", mat)
	_blob(item_mesh, Vector3(0, 0.15, 0), mat, root)
	var dark := _mat(Color(0.12, 0.0, 0.25))
	for i in 8:                                                 # flower-like top
		var a := TAU * float(i) / 8.0
		_sphere(0.06, Vector3(0.14 * cos(a), 0.29, 0.14 * sin(a)), dark, root)
	_sphere(0.07, Vector3(0, 0.3, 0), dark, root)
	add_child(root)
	return root


func _led(key: String, pos: Vector3, label: String) -> void:
	var m := _mat(METAL, 0.5)
	var s := _sphere(0.1, pos, m, self)
	leds[key] = s
	_label3d(label, pos + Vector3(0.0, 0.3, 0.0), 24)


func _set_led(key: String, on: bool, colour: Color) -> void:
	var mi: MeshInstance3D = leds[key]
	var mat := mi.material_override as StandardMaterial3D
	mat.albedo_color = colour if on else METAL
	mat.emission_enabled = on
	mat.emission = colour
	mat.emission_energy_multiplier = 1.5


func _build_cell() -> void:
	var steel := _mat(METAL, 1.0, 0.5)
	# floor, yellow frame, store area, transport and bin
	_box(Vector3(10.4, 0.1, 7.4), Vector3(-0.1, -0.06, 1.1), _mat(FLOOR), self)
	_box(Vector3(1.2, 0.12, 2.4), Vector3(STORE_X - 0.1, 0.0, 0.0), _mat(FLOOR_DARK), self)               # store
	_box(Vector3(0.7, 0.14, 0.9), Vector3(STORE_X, 0.01, 0.0), _mat(BIN, 1.0, 0.2), self)
	var yel := _mat(Color(0.9, 0.85, 0.05))
	_box(Vector3(10.4, 0.04, 0.08), Vector3(-0.1, 0.0, -2.55), yel, self)
	_box(Vector3(10.4, 0.04, 0.08), Vector3(-0.1, 0.0, 4.75), yel, self)
	_box(Vector3(0.08, 0.04, 7.4), Vector3(-5.3, 0.0, 1.1), yel, self)
	_box(Vector3(0.08, 0.04, 7.4), Vector3(5.1, 0.0, 1.1), yel, self)
	var belt_len := 4.9
	_box(Vector3(belt_len, 0.12, 1.0), Vector3(-0.6 + belt_len / 2.0, 0.06, CONV_Z), _mat(BELT), self)
	_box(Vector3(belt_len, 0.1, 0.06), Vector3(-0.6 + belt_len / 2.0, 0.16, CONV_Z - 0.52), steel, self)
	_box(Vector3(belt_len, 0.1, 0.06), Vector3(-0.6 + belt_len / 2.0, 0.16, CONV_Z + 0.52), steel, self)
	_box(Vector3(0.8, 0.5, 1.2), Vector3(4.3, 0.25, CONV_Z), _mat(BIN, 1.0, 0.1), self)                      # green bin at the end
	_label3d("Transport  (R_YH11 / R_XGH11)", Vector3(2.0, 0.8, CONV_Z + 0.9), 26)
	_label3d("Store", Vector3(STORE_X, 0.9, -1.0), 28)
	# the path of the item (arc around the robot, radius = item position)
	var arc := _mat(PATH)
	for i in 41:
		var a := deg_to_rad(90.0 * float(i) / 40.0)
		var ab := _box(Vector3(0.22, 0.02, 0.05), Vector3(-CONV_Z * cos(a), 0.01, CONV_Z * sin(a)), arc, self)
		ab.rotation.y = a - PI / 2.0                               # along the arc
	# robot base and turntable
	var base := _superellipsoid(0.88, 0.88, 0.25, 0.28, 0.28)
	_blob(base, Vector3(0, 0.25, 0), _mat(ORANGE, 1.0, 0.1), self)
	_cyl(0.6, 0.06, Vector3(0, 0.52, 0), _mat(ORANGE_DARK), Vector3.ZERO)
	_cyl(0.12, 0.08, Vector3(0, 0.55, 0), steel)
	state_label = _label3d("", Vector3(0, 1.9, 0), 40)
	# 6-axis arm (KUKA style): A1 turret = arm_pivot (rotates about the vertical axis), A2 shoulder, A3 elbow,
	# A4 forearm roll, A5 wrist pitch, A6 flange roll; the tool points down.  Motion = inverse kinematics of the
	# model's rotation / extension, the wrist keeps the tool vertical.
	arm_pivot.position = Vector3(0, PIVOT_Y, 0)
	add_child(arm_pivot)
	var org := _mat(ORANGE, 1.0, 0.1)
	var orgd := _mat(ORANGE_DARK, 1.0, 0.2)
	var blk := _mat(Color(0.18, 0.18, 0.2), 1.0, 0.3)
	_box(Vector3(0.62, 0.8, 0.8), Vector3(0.0, 0.2, 0.0), org, arm_pivot)                       # turret
	_box(Vector3(0.5, 0.5, 0.6), Vector3(-0.45, 0.2, 0.0), orgd, arm_pivot)                       # counterweight
	arm_pivot.add_child(shoulder)
	shoulder.position = SHOULDER
	_arm_cyl(0.27, 0.56, Vector3.ZERO, orgd, shoulder)                                              # A2 joint
	_box(Vector3(L1, 0.3, 0.34), Vector3(L1 / 2.0, 0.0, 0.0), org, shoulder)
	shoulder.add_child(elbow)
	elbow.position = Vector3(L1, 0.0, 0.0)
	_arm_cyl(0.22, 0.5, Vector3.ZERO, orgd, elbow)                                                  # A3 joint
	_box(Vector3(L2 - 0.5, 0.25, 0.28), Vector3(0.25 + (L2 - 0.5) / 2.0, 0.0, 0.0), org, elbow)
	elbow.add_child(a4_part)                                                                       # A4: roll in the forearm end
	a4_part.position = Vector3(L2 - 0.35, 0.0, 0.0)
	_box(Vector3(0.3, 0.3, 0.3), Vector3.ZERO, blk, a4_part)
	elbow.add_child(wrist)
	wrist.position = Vector3(L2, 0.0, 0.0)
	_arm_cyl(0.16, 0.38, Vector3.ZERO, orgd, wrist)                                                # A5 joint
	wrist.add_child(a6_part)                                                                       # A6 flange (tool axis = wrist +x)
	a6_part.position = Vector3(LW - 0.25, 0.0, 0.0)
	_box(Vector3(LW - 0.25, 0.16, 0.16), Vector3((LW - 0.25) / 2.0 * -1.0 + 0.0, 0.0, 0.0), steel, a6_part)
	_box(Vector3(0.08, 0.3, 0.3), Vector3(0.04, 0.0, 0.0), blk, a6_part)
	# gripper: located at the grip point (item centre), pointing down; jaws open / close along the arm's sideways axis
	arm_pivot.add_child(grip_node)
	_box(Vector3(0.3, 0.14, 1.2), Vector3(0.0, 0.28, 0.0), steel, grip_node)
	for j in [jaw_a, jaw_b]:
		var jm := BoxMesh.new()
		jm.size = Vector3(0.4, 0.34, 0.08)
		(j as MeshInstance3D).mesh = jm
		(j as MeshInstance3D).material_override = steel
		grip_node.add_child(j)
	carried_item = _make_item()
	remove_child(carried_item)
	grip_node.add_child(carried_item)
	carried_item.position = Vector3(0, -0.15, 0)
	store_item = _make_item()
	store_item.position = Vector3(STORE_X, 0.14, 0.0)
	# processing beam
	var bm := CylinderMesh.new()
	bm.top_radius = 0.05
	bm.bottom_radius = 0.05
	bm.height = 1.0
	beam.mesh = bm
	beam_mat = _mat(Color(1.0, 0.55, 0.1), 0.8)
	beam_mat.emission_enabled = true
	beam_mat.emission = Color(1.0, 0.45, 0.05)
	beam.material_override = beam_mat
	beam.rotation_degrees = Vector3(0, 0, 90)
	beam.visible = false
	arm_pivot.add_child(beam)
	# holder: two clamp jaws around the first transport position
	for k in [clamp_a, clamp_b]:
		var cm := BoxMesh.new()
		cm.size = Vector3(0.1, 0.3, 0.7)
		(k as MeshInstance3D).mesh = cm
		(k as MeshInstance3D).material_override = steel
		(k as MeshInstance3D).position = Vector3(0, BELT_TOP + 0.18, CONV_Z)
		add_child(k)
	_box(Vector3(1.4, 0.06, 0.08), Vector3(0, BELT_TOP + 0.36, CONV_Z - 0.45), steel, self)
	_box(Vector3(1.4, 0.06, 0.08), Vector3(0, BELT_TOP + 0.36, CONV_Z + 0.45), steel, self)
	_label3d("Holder  (R_YH02 / R_YL02)", Vector3(0.0, 1.0, CONV_Z - 1.0), 26)
	# status lamps: gripper H / L, holder H / L, transport motor running
	_led("gh", Vector3(-2.7, 0.2, -1.9), "gripper H")
	_led("gl", Vector3(-2.1, 0.2, -1.9), "gripper L")
	_led("hh", Vector3(-0.9, 0.2, -1.9), "holder H")
	_led("hl", Vector3(-0.3, 0.2, -1.9), "holder L")
	_led("m", Vector3(1.5, 0.2, -1.9), "motor M1")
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
	var scroll := ScrollContainer.new()
	scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	panel.add_child(scroll)
	var box := VBoxContainer.new()
	box.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	scroll.add_child(box)

	_heading(box, "Robot")
	_spin(box, "Rotation time [s]", 1.0, 60.0, 0.5, "rotation_time")
	_spin(box, "Extend / retract time [s]", 1.0, 60.0, 0.5, "extend_time")
	_spin(box, "Processing time [s]", 0.0, 600.0, 0.5, "processing_time")
	_spin(box, "BH01 / BH02 pulse hold [s]", 0.0, 5.0, 0.05, "pulse_hold_s")
	_button(box, "Reset simulation", func() -> void:
		reset_seq += 1
		_send_ui())
	_heading(box, "Gripper (R_YH01 / R_YL01)")
	_spin(box, "Action delay low [s]", 0.0, 30.0, 0.05, "gripper_ad_low")
	_spin(box, "Transit delay high [s]", 0.05, 60.0, 0.05, "gripper_t_high")
	_spin(box, "Action delay high [s]", 0.0, 30.0, 0.05, "gripper_ad_high")
	_spin(box, "Transit delay low [s]", 0.05, 60.0, 0.05, "gripper_t_low")
	_check(box, "Safeguard High (FSH01)", "fsh01")
	_check(box, "Safeguard Low (FSL01)", "fsl01")
	_check(box, "Force feedbacks true (FH01)", "fh01")
	_check(box, "Force feedbacks false (FL01)", "fl01")
	_heading(box, "Holder (R_YH02 / R_YL02)")
	_spin(box, "Action delay low [s]", 0.0, 30.0, 0.05, "holder_ad_low")
	_spin(box, "Transit delay high [s]", 0.05, 60.0, 0.05, "holder_t_high")
	_spin(box, "Action delay high [s]", 0.0, 30.0, 0.05, "holder_ad_high")
	_spin(box, "Transit delay low [s]", 0.05, 60.0, 0.05, "holder_t_low")
	_check(box, "Safeguard High (FSH02)", "fsh02")
	_check(box, "Safeguard Low (FSL02)", "fsl02")
	_check(box, "Force feedbacks true (FH02)", "fh02")
	_check(box, "Force feedbacks false (FL02)", "fl02")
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
	var has_item := bool(msg.get("has_item", false))
	var gpos := float(msg["gripper"])
	var hpos := float(msg["holder"])
	# arm: turret direction at 0 deg = -X (store), at 90 deg = +Z (transport); the tool (gripper, item centre) sits at
	# radius r + ITEM_OFF, high while travelling and low at the pickup / drop position (extension near 100 %)
	arm_pivot.rotation.y = deg_to_rad(rot) + PI
	var r := R0 + ext / 100.0 * (R_MAX - R0)
	var tool_r := r + ITEM_OFF
	var lift := smoothstep(70.0, 100.0, ext)
	var tool_y := lerpf(TOOL_HIGH, TOOL_LOW, lift)                  # world height of the grip point
	grip_node.position = Vector3(tool_r, tool_y - PIVOT_Y, 0.0)
	_arm_ik(tool_r - SHOULDER.x, tool_y - PIVOT_Y + LW - SHOULDER.y)
	var hg := 0.5 - 0.19 * gpos
	jaw_a.position = Vector3(0.0, 0.0, hg)
	jaw_b.position = Vector3(0.0, 0.0, -hg)
	carried_item.visible = has_item
	carried_item.position = Vector3(0, -0.15, 0.0)
	((carried_item.get_meta("mat")) as StandardMaterial3D).albedo_color = _argb(0xFF400080)
	var item_ready := (int(cmdd.get("YR", 0)) == 1 or state in [1, 2, 3]) and not has_item
	store_item.visible = item_ready
	# holder clamp jaws (closed = High)
	var ch := 0.45 - 0.15 * hpos
	clamp_a.position.x = ch
	clamp_b.position.x = -ch
	# processing beam
	beam.visible = state == 10
	if beam.visible:
		# from the gripper nose to the item in the holder (arm_pivot frame: x = outward, y = world - PIVOT_Y)
		var p0 := Vector3(tool_r + 0.25, tool_y - PIVOT_Y, 0.0)
		var p1 := Vector3(CONV_Z - 0.3, BELT_TOP + 0.15 - PIVOT_Y, 0.0)
		var dv := p1 - p0
		var blen := maxf(0.1, dv.length())
		var bb := Basis(Quaternion(Vector3.UP, dv / blen)).scaled_local(Vector3(1.0, blen, 1.0))
		beam.transform = Transform3D(bb, (p0 + p1) / 2.0)
		beam_mat.emission_energy_multiplier = 1.5 + 1.5 * sin(Time.get_ticks_msec() * 0.03)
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
			((nd.get_meta("mat")) as StandardMaterial3D).albedo_color = _argb(int(it[2]))
	# lamps
	_set_led("gh", bool(out.get("XGH01", false)), LED_HIGH)
	_set_led("gl", bool(out.get("XGL01", false)), LED_LOW)
	_set_led("hh", bool(out.get("XGH02", false)), LED_HIGH)
	_set_led("hl", bool(out.get("XGL02", false)), LED_LOW)
	_set_led("m", bool(out.get("XGH11", false)), LED_MOTOR)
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
