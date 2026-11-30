# Project context: robot cell (seventh simulation)

Same pattern as the other simulations (transport-sim for the two-state model, level/jacket-sim for the hub client); joins the common OPC UA hub
(`../plc-hub`, port 4840, ns=2).  Hub folder `Simulations/Robot`; UDP 9882/9883; standalone endpoint 4846.

- Source: user's library XML `RobotSimulator.xml` (`fbRobotSimulator` FSM, `tRobotSimulatorPef`, `tRobotSimulatorItem`) plus the 2D mimic picture and
  the IO list.  `fbSRamp`, `fbEucTwoStates`, `fbEucTwoStatesAni` were NOT included (inferred, see README).
- User statements: the robot is NOT controlled by the PLC (they exchange commands/states via XR/YR); robot movement can be freely simulated but it must
  take the item at the pickup position and put the processed item on the transport after processing; the PLC controls the gripper and a holder
  (item fixture at the position where the robot processes).
- IO: 16 tags (7 PLC->sim, 9 sim->PLC) as in the README; Y = PLC output, X = PLC input; the block's XR/YR/XG/YG are crossed (R_YR = block XR).
  `R_BH01`/`R_BH02` were listed under %Q by the user but are block outputs -> implemented sim->PLC (assumption to confirm); R_BH02 = "cleared store"
  (the user's comment said "Robot Ready").  Addresses overlap in the supplied list (proposal in README).
- Model `robotsim/model.py`: FSM states/thresholds ported exactly; ramps = critically damped smoothing with in-position time = configured time;
  one-cycle pulses stretched (`pulse_hold_s`); transport queue + animation gated by holder-low and motor-high; first-position gating for the next pickup.
  `robotsim/plc.py` `CellPlc` = PLC side (gripper/holder Low = open, High = closed; motor always on; holder opened on 'done'), used by the mock PLC and tests.
- Geometry (Godot): arm tip distance R = 1.35 + ext% * 2.0 m; store at x = -3.75 (item centre = tip + 0.4), holder / first transport slot at (0, 3.75),
  1 transport tick = 1 cm.  Layout follows the mimic (store left, robot top right, conveyor at the bottom).
- Godot (`godot/main.gd`): 3D cell with rotating telescopic arm, gripper jaws, holder clamp, conveyor with items (rounded flower-top blocks), green bin,
  arc path, status lamps, processing beam, panel with the PEF parameters/forces.  WRITTEN WITHOUT RUNNING GODOT - the user checks it.
- Tests: `python -m pytest -q` in `robot-sim` (11 pass).  Never put passwords/tokens in the repo.
- Godot (user request): the control panel is semi-transparent (`_style_panel()`).
- Godot (user request): the arm is a 6-axis KUKA-style robot (A1 turret = model rotation, A2/A3 upper arm + forearm, A5 wrist keeps the tool vertical, A4/A6 are visual roll joints held at 0, tool pointing down).  The model is unchanged (2 DOF: rot, ext); `_arm_ik` does the planar 2-link inverse kinematics for the grip point at radius R+0.4, height TOOL_HIGH 1.0 m while travelling and TOOL_LOW 0.3 m near ext 100 % (pickup / drop).  Processing beam goes from the gripper nose to the item in the holder.  Not run in Godot - user checks.
- Godot (user request, second round): holder jaws rotated 90 deg (clamp across the belt, no support frame); the item is the untreated transport-sim item (rounded block, grey 0xD0D0D0, flower top removed) and is painted the transport-sim blue (0x000065) while processing (items at the work position < 40 ticks: grey -> blue with the paint progress, beyond: blue); conveyor like the transport-sim one (belt on legs, metal side frames, moving stripes while R_XGH11, work position = yellow marking + gate frame, BELT_TOP 0.5 for belt and store); conveyor motor = the transport-sim motor (`_add_motor` scaled x3, rounded, fins, shaft into the frame); LEDs (commands YH01/YL01, YH02/YL02, YH11 + feedbacks XGH01/XGL01, XGH02/XGL02, XGH11) sit on the gripper body, the holder clamp jaw and the motor.
  Paint gun (view only, the model just times PROCESSING): `PAINT_KF` keyframes over the processing time: park gripper on the rack (GRIP_SLOT), take the paint gun (GUN_SLOT), spray in a raster over the item (cone from the nozzle), put the gun back, take the gripper, return to the model pose (start and end pose = model pose so there is no jump).  Not run in Godot - user checks.
- Godot (user request, third round): delivered items roll off the belt end (x = 3.6 m = model offload position 360 ticks) into an open green bin (`_spawn_fall`/`_update_falls`, triggered by `delivered` increments, 4 resting slots); green path arc removed; Store / Gripper / Paint gun captions at the pedestal bases; gripper = round horizontal rod with short jaws (0.085 high) sliding inside it, grip point T = item centre + 0.04, rod bottom at the item top; holder jaws 0.075 high; arm = rounded rods (`_rod`, lathe mesh) joint to joint with small sphere joints (A2/A3/A5), collar (A4) and disc (A6).  Not run in Godot - user checks.
- Godot (fourth round): gripper jaws are 0.1 wide blocks reaching up into the round rod (visible part 0.085); arm links are square-profile rods with rounded edges (`_sq_rod`), joints A2/A3/A5 are rounded cylinders (axis Z, `_rod` with edge 0.05); the yellow perimeter is a safety fence (`_fence`: yellow posts and rails, transparent mesh panels, 1.4 m high).  Not run in Godot - user checks.
- Fix: moving gripper jaws lost their height (position y was set to 0 every frame) -> now JAW_Y; jaws 0.22 high (0.12 visible); the turret is a cube with rounded edges (was a ball-like rounded cylinder).
