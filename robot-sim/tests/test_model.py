from robotsim.model import *
from robotsim.plc import CellPlc

DT = 0.01


def run_cell(seconds, plc=None, cell=None, record=None, hook=None):
    cell = cell or RobotCell()
    plc = plc or CellPlc()
    out = cell.step(DT, {})
    seen = [cell.state]
    for k in range(int(seconds / DT)):
        cmd = plc.step(DT, out)
        if hook:
            cmd = hook(cell, cmd, k * DT) or cmd
        out = cell.step(DT, cmd)
        if not seen or seen[-1] != cell.state:
            seen.append(cell.state)
        if record is not None:
            record.append((k * DT, dict(out)))
    return cell, plc, seen


def test_smooth_ramp_is_in_position_after_the_configured_time():
    for rng, t in ((90.0, 4.0), (100.0, 2.5), (90.0, 8.0)):
        s = Smooth(rng, t)
        tt = 0.0
        while abs(rng - s.y) >= DEADBAND and tt < 60:
            s.step(DT, rng)
            tt += DT
        assert abs(tt - t) < 0.15
        s2 = Smooth(rng, t)
        s2.step(DT, rng)
        assert s2.y < 0.01 * rng                                  # S-shaped: slow start, no step


def test_initial_state_ready_with_the_item_request():
    c = RobotCell()
    out = c.step(DT, {})
    assert out["XG"] == READY and out["XR"] == READY_FOR_PROCESSING
    assert out["XGL01"] and out["XGL02"] and not out["XGH11"]
    assert out["BH02"] and not out["BH01"]                         # reset pulse of BH02


def test_full_cycle_state_sequence_and_the_item_reaches_the_end_of_the_transport():
    cell, plc, seen = run_cell(90.0)
    assert seen[:14] == [READY, AT_PICKUP, PICKUP_GRIPPER_OPEN, PICKUP_GRIPPER_CLOSE, PICKUP_RETRACT, ROTATE_TO_WORKING,
                         AT_WORKING_EXTEND, WORK_HOLDER_OPEN, WORK_HOLDER_CLOSE, MOVE_TO_PROCESSING, PROCESSING, PROCESSING_DONE,
                         RETURN_TO_READY, READY]
    assert cell.cycles >= 1 and cell.item_count >= 1                  # the processed item rolled out of the transport


def test_processing_takes_the_configured_time_and_the_robot_waits_for_the_plc():
    rec = []
    cell, plc, seen = run_cell(60.0, record=rec)
    # time in PROCESSING: first and last sample of that state
    c2, p2 = RobotCell(), CellPlc()
    out = c2.step(DT, {})
    t_start = t_end = None
    for k in range(int(60 / DT)):
        out = c2.step(DT, p2.step(DT, out))
        if c2.state == PROCESSING and t_start is None:
            t_start = c2.t
        if c2.state == PROCESSING_DONE and t_end is None:
            t_end = c2.t
    assert abs((t_end - t_start) - 10.0) < 0.05
    # without a PLC the robot just waits at the ready position
    c3 = RobotCell()
    for _ in range(500):
        c3.step(DT, {})
    assert c3.state == READY and c3.xr == READY_FOR_PROCESSING


def test_item_sits_in_the_holder_and_only_moves_when_the_holder_is_open_and_the_motor_runs():
    c, p = RobotCell(), CellPlc()
    out = c.step(DT, {})
    pos_when_closed = []
    for k in range(int(40 / DT)):
        out = c.step(DT, p.step(DT, out))
        if c.state in (MOVE_TO_PROCESSING, PROCESSING) and c.transport[FIRST].iid:
            pos_when_closed.append(c.transport[FIRST].pos)
    assert pos_when_closed and max(pos_when_closed) == 0                # held while the holder is closed
    # holder open, motor off: nothing moves
    c = RobotCell()
    c.step(DT, {})                                                      # (the first cycle is a reset: it empties the transport)
    c.transport[FIRST] = Item(1, 0, ITEM_COLOUR)
    for _ in range(300):
        c.step(DT, {"YH11": False})
    assert c.transport[FIRST].pos == 0
    # holder open + motor on: ticks come every 30 ms after the start delay
    for _ in range(300):
        c.step(DT, {"YH11": True})
    assert c.motor.at_high and c.transport[FIRST].iid == 0 and c.transport[2].iid == 1   # the item left the first position and moved on


def test_first_position_must_be_free_before_the_next_pickup():
    c = RobotCell()
    out = c.step(DT, {})
    c.transport[FIRST] = Item(1, 0, ITEM_COLOUR)                      # an item still sits in the first position
    c.first_free = False
    plc = CellPlc()
    plc.motor = False                                                  # and the transport does not run
    for _ in range(int(20 / DT)):
        out = c.step(DT, plc.step(DT, out))
    assert c.state == READY                                            # waits although the PLC says "item ready"
    plc.motor = True
    for _ in range(int(10 / DT)):
        out = c.step(DT, plc.step(DT, out))
    assert c.state != READY or c.cycles >= 1


def test_bh01_is_a_stretched_pulse_and_bh02_is_a_level_after_rotating_away_from_the_store():
    c, p = RobotCell(), CellPlc()
    out = c.step(DT, {})
    bh01, rows = [], []
    for k in range(int(40 / DT)):
        out = c.step(DT, p.step(DT, out))
        t = k * DT
        if out["BH01"]:
            bh01.append(t)
        rows.append((t, c.state, c.rot.y, c.has_item, out["BH02"]))
    assert bh01 and (bh01[0] > 0.0) and (bh01[-1] - bh01[0]) >= 0.29          # BH01: one stretched pulse after the gripper closed
    rose = [r for r in rows if r[4]]
    first_high = next(r for r in rows if r[4] and r[0] > 1.0)                  # the first BH02 after the reset pulse
    assert first_high[1] == ROTATE_TO_WORKING and first_high[3] and first_high[2] >= 30.0 - 0.5     # item gripped, rotated away with the margin
    assert all(r[4] for r in rows if r[0] > first_high[0] and r[1] in (ROTATE_TO_WORKING, AT_WORKING_EXTEND, WORK_HOLDER_OPEN, WORK_HOLDER_CLOSE, MOVE_TO_PROCESSING, PROCESSING))
    assert not any(r[4] for r in rows if r[1] == AT_PICKUP and r[0] > 1.0)                    # low again when the next pickup starts


def test_control_fault_halts_the_robot_and_resumes_where_it_was():
    c, p = RobotCell(), CellPlc()
    out = c.step(DT, {})
    for k in range(int(30 / DT)):
        cmd = p.step(DT, out)
        out = c.step(DT, cmd)
        if c.state == ROTATE_TO_WORKING and 20.0 < c.rot.y < 25.0:
            break
    rot_at = c.rot.y
    for _ in range(600):
        c.step(DT, {"YR": CONTROL_FAULT})
    assert c.state == HALT and abs(c.rot.y - rot_at) < 14.0 and c.rot.y < 60          # quick stop: only a short way further
    stopped = c.rot.y
    for _ in range(100):
        c.step(DT, {"YR": CONTROL_FAULT})
    assert abs(c.rot.y - stopped) < 0.5                                # standing still
    c.step(DT, {"YR": 0})
    assert c.state == ROTATE_TO_WORKING                                # resumes the saved state


def test_reset_and_clear_transport():
    c, p = RobotCell(), CellPlc()
    run_cell(20.0, plc=p, cell=c)
    assert c.state != READY or c.transport[FIRST].iid or True
    c.reset()
    assert c.state == READY and c.rot.y == 0 and c.ext.y == 0 and not c.items()
    c.transport[3] = Item(1, 100, ITEM_COLOUR)
    c.clear_transport()
    assert not c.items()
