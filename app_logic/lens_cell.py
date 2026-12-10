"""Shared building blocks of the lens alignment cell, used by the tasks and the manual actions.

The cell: a Meca500 (`robot`) with a Tulip gripper (`gripper`) picks a lens
from a holder of `n_slots` slots, holds it in a laser beam in front of a GigE
camera (`camera`), and moves it so the beam spot matches target circles that
`beam_analysis` (run by the `vision` device) draws on screen.

Poses and the tool frame are ROBOT variables, set by the robot program
"init" (run with StartProgram before they are read, see robot_vars()):
trf, slot1_pose (gripper down on the lens in slot 1), slot1_pose_up (above
slot 1, approach / retreat), slot_pitch
(pose offset from one slot to the next), slot_sideways_dist (the horizontal
slide into / out of the lens at the slot, see pick() / place()), align_pose,
park_pose. Speeds (cart_lin_vel / cart_acc for transfers, beam_lin_vel /
beam_acc for the moves in front of the camera, see set_speed()) and
alignment settings are params in context.yaml (Variables tab). Two
persistent variables track the lenses:

* ``held_lens``: slot of the lens in the gripper, 0 = none;
* ``next_slot``: slot the next PROD cycle (or Pick up) takes its lens from.

Stop / abort: every robot move first checks ``context.abort_requested()``
(ABORT clears the robot's queue, but code waiting on the camera would
otherwise carry on and send the next move), and alignment ends between moves
on ``context.stop_requested()``.
"""

from __future__ import annotations

import dataclasses
import time
from typing import Dict, Optional

import numpy as np

# Imported both ways: as the "app_logic" package (repo layout, Docker), or flat
# when the workspace folder itself is on sys.path. Either way this is the same
# module object the vision device runs, so enable_targets() & co. reach it.
try:
    from . import beam_analysis
    from .beam_alignment import (AlignAborted, AlignConfig, MecademicLensRobot, ResultReader,
                                 _area_centre, align, calibrate)
except ImportError:  # pragma: no cover - depends on how the workspace is loaded
    import beam_analysis
    from beam_alignment import (AlignAborted, AlignConfig, MecademicLensRobot, ResultReader,
                                _area_centre, align, calibrate)

ROBOT = "robot"
GRIPPER = "gripper"
VISION = "vision"

# Defaults (the same values are declared in context.yaml; these apply when the
# context file is missing an entry).
DEFAULTS = {
    "cart_lin_vel": 25.0,      # transfers: pick, place, to the beam, park
    "cart_acc": 25.0,
    "beam_lin_vel": 25.0,      # in front of the camera: calibration, alignment, logo
    "beam_acc": 25.0,
    "n_slots": 4,
    "gripper_open_wait_s": 5.0,
    "gripper_close_wait_s": 2.0,
    "n_targets": 5,
    "z_limit_mm": 5.0,
    "z_scan_mm": 0.0,
    "max_dz_mm": 10.0,
    "max_step_mm": 5.0,
    "cal_step_mm": 1.0,
    "target_timeout_s": 120.0,
    "start_beam_diameter_um": 0.0,
    "start_beam_tolerance_um": 30.0,
    "no_lens_diameter_um": 1250.0,
    "draw_logo": True,
    "logo_width_frac": 0.6,
    "logo_spot_um": 0.0,
    "logo_stroke_s": 2.5,
}

#: The Mecademic M, as the beam draws it: one stroke from the bottom of the
#: left leg, over both peaks, to the bottom of the right leg. (u, v) in
#: [0, 1], u to the right, v up. This is the centre line of the M in the
#: official logo SVG (stroke 25.4 wide with round ends; feet at (80.2, 399.9)
#: and (254.4, 399.9), peaks at x 123.8 / 210.8, y 294.2, valley at
#: (167.3, 399.9): it goes all the way down to the baseline).
LOGO_M = ((0.0, 0.0), (0.2503, 1.0), (0.5, 0.0), (0.7497, 1.0), (1.0, 0.0))
#: Width / height of that centre line (174.2 / 105.7).
LOGO_ASPECT = 1.649
#: Line thickness / centre-line width in the logo (25.4 / 174.2): the
#: automatic spot diameter, so the drawn M has the logo's proportions.
LOGO_STROKE = 0.1458


class CellError(RuntimeError):
    """A cell state that forbids the action (e.g. no lens in the gripper)."""


class NoLensError(CellError):
    """The beam at the start of calibration is larger than no_lens_diameter_um:
    the raw laser reaches the camera, so no lens is in the beam (empty slot,
    lens dropped / not gripped). PROD returns the "lens" and skips that slot
    for the rest of the run; other tasks fault."""


# ---------------------------------------------------------------------------
# Params
# ---------------------------------------------------------------------------
def param(context, name: str):
    default = DEFAULTS[name]
    return context.get_param(name, default) if context is not None else default


# ---------------------------------------------------------------------------
# Robot variables: poses and tool frame, set on the robot by its "init" program
# ---------------------------------------------------------------------------
INIT_PROGRAM = "init"
#: name -> kind ("pose": 6 numbers x, y, z, rx, ry, rz in mm / degrees, WRF;
#: "number"; "pose?": a pose, or empty / 0 for "not set").
ROBOT_VARS = {
    "trf": "pose",             # tool frame set before every move (alignment moves are in it)
    "slot1_pose": "pose",      # gripper DOWN on the lens in slot 1 (where it closes / opens)
    "slot1_pose_up": "pose",   # above slot 1 (approach / retreat); other slots: + pitch
    "slot_pitch": "pose",      # offset from one slot to the next, e.g. (8.333, 0, 0, 0, 0, 0)
    "slot_sideways_dist": "pose?",  # slide onto the lens before closing (pick) / off it
                                    # after opening (place); not set = straight down / up
    "align_pose": "pose",      # lens in the beam, where calibration starts
    "park_pose": "pose?",      # HOME pose; not set = above slot 1
    "shipment": "pose?",       # SHIPMENT position in JOINTS (6 angles, degrees; MoveJoints);
                               # required by SHIPMENT only
}


def load_robot_vars(devices: Dict) -> dict:
    """Run the robot program "init" (it sets the variables), wait for it, then
    read every ROBOT_VARS entry from robot.api.variables. Cached on the robot
    device until the next call (setup_motion calls it at the start of every
    task / move sequence, so a change on the robot is picked up)."""
    robot = devices[ROBOT]
    api = robot.api
    api.StartProgram(INIT_PROGRAM)
    api.WaitIdle()
    values, missing = {}, []
    deadline = time.monotonic() + 2.0          # values reach us over the connection
    for name, kind in ROBOT_VARS.items():
        while True:
            try:
                raw = getattr(api.variables, name)
                break
            except AttributeError:
                if time.monotonic() > deadline:
                    raw = None
                    break
                time.sleep(0.05)
        if raw is None and kind != "pose?":
            missing.append(name)
            continue
        values[name] = _robot_value(name, kind, raw)
    if missing:
        raise CellError(f"robot variable(s) {', '.join(missing)} not found after running the "
                        f"robot program '{INIT_PROGRAM}': it must create / set them")
    robot._lens_vars = values
    return values


def _robot_value(name: str, kind: str, raw):
    if kind == "number":
        try:
            return float(raw[0] if isinstance(raw, (list, tuple)) else raw)
        except (TypeError, ValueError, IndexError):
            raise CellError(f"robot variable {name} = {raw!r} is not a number") from None
    if kind == "pose?" and (raw is None or isinstance(raw, (int, float)) or raw in ("", [], ())):
        return None                                        # not set
    if isinstance(raw, str):
        raw = [v for v in raw.replace(";", ",").split(",") if v.strip()]
    try:
        values = [float(v) for v in raw]
    except (TypeError, ValueError):
        raise CellError(f"robot variable {name} = {raw!r} is not a pose") from None
    if kind == "pose?" and (not values or not any(values)):
        return None
    if len(values) != 6:
        raise CellError(f"robot variable {name}: expected 6 numbers (x, y, z, rx, ry, rz), "
                        f"got {raw!r}")
    return values


def robot_var(devices: Dict, name: str):
    """A robot variable (ROBOT_VARS), loaded with load_robot_vars() if not yet."""
    values = getattr(devices[ROBOT], "_lens_vars", None) or load_robot_vars(devices)
    value = values.get(name)
    return list(value) if isinstance(value, list) else value


def slot_poses(devices: Dict, context, slot: int) -> tuple[list[float], list[float]]:
    """(up, down) poses of lens slot *slot* (1-based): down = slot1_pose +
    (slot - 1) x slot_pitch (a pose offset: any direction, e.g. a rotated
    holder); up = slot1_pose_up + the same offset."""
    n = int(param(context, "n_slots"))
    if not 1 <= int(slot) <= n:
        raise CellError(f"slot {slot} is not a valid lens slot (1..{n})")
    pitch = robot_var(devices, "slot_pitch")
    k = int(slot) - 1
    down = [b + k * p for b, p in zip(robot_var(devices, "slot1_pose"), pitch)]
    up = [b + k * p for b, p in zip(robot_var(devices, "slot1_pose_up"), pitch)]
    return up, down


def slot_side_poses(devices: Dict, context, slot: int) -> tuple[list[float], list[float]]:
    """(up, down) poses beside slot *slot*: its slot_poses() minus
    slot_sideways_dist (a pose offset, WRF, like slot_pitch). pick() comes down
    here and slides by +slot_sideways_dist onto the lens before closing;
    place() opens at the slot and slides back here before going up. With
    slot_sideways_dist not set these are the slot poses themselves."""
    up, down = slot_poses(devices, context, slot)
    side = robot_var(devices, "slot_sideways_dist")
    if not side:
        return up, down
    return ([u - s for u, s in zip(up, side)], [d - s for d, s in zip(down, side)])


def park_pose(devices: Dict, context) -> list[float]:
    return robot_var(devices, "park_pose") or slot_poses(devices, context, 1)[0]


def held_lens(context) -> int:
    return int(context.get_variable("held_lens", 0)) if context is not None else 0


# ---------------------------------------------------------------------------
# Robot
# ---------------------------------------------------------------------------
def check_abort(context) -> None:
    if context is not None and context.abort_requested():
        raise AlignAborted("aborted")


SPEEDS = {
    # transfers (pick, place, to the beam, park, shipment)
    "transfer": ("cart_lin_vel", "cart_acc"),
    # in front of the camera (calibration, alignment, logo)
    "beam": ("beam_lin_vel", "beam_acc"),
}


def set_speed(devices: Dict, context, kind: str) -> None:
    """Cartesian speed and acceleration for *kind* of move ("transfer" or "beam")."""
    vel, acc = SPEEDS[kind]
    robot = devices[ROBOT]
    robot.api.SetCartLinVel(float(param(context, vel)))
    robot.api.SetCartAcc(float(param(context, acc)))


def setup_motion(devices: Dict, context) -> None:
    """Tool frame and transfer speed, set before the cell's transfer moves
    (calibration / alignment switch to the beam speed, set_speed)."""
    robot = devices[ROBOT]
    check_abort(context)
    load_robot_vars(devices)
    publish_geometry(devices, context)
    robot.api.SetTrf(*robot_var(devices, "trf"))
    set_speed(devices, context, "transfer")
    robot.api.WaitIdle()


def _publish(context, channel: str, value) -> None:
    """context.publish for the custom view; never lets the display cost a cycle."""
    publish = getattr(context, "publish", None)
    if publish is None:
        return
    try:
        publish(channel, value)
    except Exception:
        pass


def publish_geometry(devices: Dict, context) -> None:
    """The cell's poses for the custom view (channel "cell_geometry"): align
    pose, every slot's up / down pose, the z limit. Published each time the
    robot variables are read (setup_motion), so the page follows the robot."""
    try:
        n = int(param(context, "n_slots"))
        slots = []
        for k in range(1, n + 1):
            up, down = slot_poses(devices, context, k)
            slots.append({"slot": k, "up": up, "down": down})
        geometry = {"align_pose": robot_var(devices, "align_pose"), "slots": slots,
                    "n_slots": n, "z_limit_mm": float(param(context, "z_limit_mm"))}
    except Exception:
        return
    _publish(context, "cell_geometry", geometry)


def _euler_matrix(rx, ry, rz) -> np.ndarray:
    """Mecademic Euler angles (degrees, mobile XYZ): R = Rx(rx) Ry(ry) Rz(rz)."""
    a, b, c = np.radians([rx, ry, rz])
    Rx = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    Ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    Rz = np.array([[np.cos(c), -np.sin(c), 0], [np.sin(c), np.cos(c), 0], [0, 0, 1]])
    return Rx @ Ry @ Rz


def offset_from_align(devices: Dict, pose) -> Optional[np.ndarray]:
    """pose - align_pose in align_pose's frame (mm; the tool-frame x / y / z
    the custom view's Lens position panels use), or None."""
    try:
        align_pose = [float(v) for v in robot_var(devices, "align_pose")]
        R = _euler_matrix(*align_pose[3:6])
        return R.T @ (np.asarray(pose[:3], float) - np.asarray(align_pose[:3]))
    except Exception:
        return None


def beam_centre_path(cal, data: Optional[dict], start_offset, n: int = 9):
    """Where the lens must be for the beam to land on the centre of the active
    area, at n heights over the calibration's z range: [[x, y, z], ...] in mm,
    offset from align_pose (start_offset: where calibration started, same
    frame). From the fitted lens model; None if it can't be worked out."""
    try:
        if start_offset is None or not data:
            return None
        geo = _area_centre(data)
        if geo is None:
            return None
        centre = geo[0]
        # calibration's p = 0 is the centred pose, not where it started
        start_offset = np.asarray(start_offset, float) + getattr(cal.lens, "origin", np.zeros(3))
        last = cal.chain.last if cal.chain is not None else None
        if last is not None:
            p_ref, c_ref = last
        elif data.get("found") and data.get("x_um") is not None:
            p_ref, c_ref = cal.lens.p, np.array([data["x_um"], data["y_um"]], float)
        else:
            return None
        zmin, zmax = cal.z_limits_mm
        out = []
        for z in np.linspace(zmin, zmax, n):
            x, y = cal.model.xy_for(p_ref, centre - c_ref, z)
            o = start_offset + np.array([x, y, z])
            if not np.all(np.isfinite(o)):
                return None
            out.append([round(float(v), 4) for v in o])
        return out
    except Exception:
        return None


def publish_calibration(context, cal, beam_centre=None, z0: Optional[float] = None) -> None:
    """The held lens's focus curve for the custom view (channel "lens_calibration").

    beam_centre: beam_centre_path() (the view's red dot: lens x / y putting the
    beam on the active area's centre, vs z). z0: calibration's z = 0 as an
    offset from align_pose; z values are published from align_pose like the
    view's lens z (None: as calibration has them)."""
    focus = getattr(cal, "focus", None)
    z0 = float(z0 or 0.0)
    value = {"lens": held_lens(context), "side": int(cal.side), "beam_centre_mm": beam_centre,
             "z_limits_mm": [round(float(v) + z0, 4) for v in cal.z_limits_mm],
             "reachable_d_um": (None if cal.reachable_d_um is None
                                else [round(float(v), 1) for v in cal.reachable_d_um])}
    if focus is not None:
        value.update(focus_z_mm=round(focus.zf + z0, 3), focus_d_um=round(focus.d0, 1),
                     um_per_mm=round(focus.k, 2),
                     points=[[round(z + z0, 3), round(d, 1)] for z, d in focus.points])
    _publish(context, "lens_calibration", value)


def move_lin(devices: Dict, context, target: list[float]) -> None:
    """One linear move, waited for; refused once ABORT was asked."""
    robot = devices[ROBOT]
    check_abort(context)
    robot.api.MoveLin(*target)
    robot.api.WaitIdle()
    check_abort(context)


def move_joints(devices: Dict, context, joints: list[float]) -> None:
    """One joint move (MoveJoints, degrees), waited for; refused once ABORT was asked."""
    robot = devices[ROBOT]
    check_abort(context)
    robot.api.MoveJoints(*joints)
    robot.api.WaitIdle()
    check_abort(context)


def current_pose(devices: Dict) -> Optional[list[float]]:
    """The robot's target pose (TRF in WRF), or None if it cannot be read."""
    try:
        p = devices[ROBOT].api.GetRtTargetCartPos()
        values = [float(v) for v in (p.data if hasattr(p, "data") else p)]
        return values if len(values) == 6 else None
    except Exception:
        return None


def park(devices: Dict, context) -> None:
    """Straight up to the park height first (if lower), then to the park pose."""
    _up_then_to(devices, context, park_pose(devices, context))


def go_to_shipment(devices: Dict, context) -> None:
    """Park (straight up to the park height first if lower, then the park
    pose), then MoveJoints to the robot variable "shipment" (joint angles)."""
    joints = robot_var(devices, "shipment")
    if not joints:
        raise CellError(f"robot variable 'shipment' is not set: the robot program "
                        f"'{INIT_PROGRAM}' must set it to the shipment joint angles "
                        f"(6 values, degrees)")
    park(devices, context)
    move_joints(devices, context, joints)


def _up_then_to(devices: Dict, context, target) -> None:
    p = current_pose(devices)
    if p is not None and p[2] < target[2] - 0.01:
        move_lin(devices, context, [p[0], p[1], target[2], *p[3:]])
    move_lin(devices, context, target)


def gripper_wait(context, name: str) -> None:
    """The settle pause after a gripper move, cut short by ABORT."""
    end = time.monotonic() + float(param(context, name))
    while time.monotonic() < end:
        check_abort(context)
        time.sleep(0.05)


GRIPPER_OPEN_TOLERANCE_PCT = 2.0


def gripper_is_open(gripper) -> bool:
    """True when the gripper reports an opening within 2 % of its open position.
    Unknown (no reading, a driver without one) counts as not open."""
    try:
        opening = float(gripper.api.position())
        return abs(opening - float(getattr(gripper, "open_position", 100.0))) \
            <= GRIPPER_OPEN_TOLERANCE_PCT
    except Exception:
        return False


def pick(devices: Dict, context, slot: int) -> None:
    """Take the lens from *slot*; held_lens is set as soon as the gripper closes.
    The gripper is opened first only if it isn't already open. Comes down
    beside the lens (slot_side_poses), slides sideways onto it
    (+slot_sideways_dist), closes, then goes straight up."""
    if held_lens(context):
        raise CellError(f"a lens (slot {held_lens(context)}) is already in the gripper: "
                        f"use Drop off first")
    setup_motion(devices, context)
    up, down = slot_poses(devices, context, slot)
    gripper = devices[GRIPPER]
    if not gripper_is_open(gripper):
        gripper.release()
        gripper_wait(context, "gripper_open_wait_s")
    side_up, side_down = slot_side_poses(devices, context, slot)
    move_lin(devices, context, side_up)
    move_lin(devices, context, side_down)
    if side_down != down:
        move_lin(devices, context, down)                 # slide onto the lens
    gripper.grip()
    if context is not None:
        context.set_variable("held_lens", int(slot))
    gripper_wait(context, "gripper_close_wait_s")
    move_lin(devices, context, up)


def place(devices: Dict, context, slot: Optional[int] = None) -> int:
    """Put the held lens back in its slot (or *slot*); held_lens back to 0. Returns the slot.
    Goes straight down onto the slot, opens, slides sideways off the lens
    (-slot_sideways_dist), then goes up."""
    slot = int(slot or held_lens(context))
    if not slot:
        raise CellError("no lens in the gripper (held_lens = 0)")
    setup_motion(devices, context)
    up, down = slot_poses(devices, context, slot)
    gripper = devices[GRIPPER]
    move_lin(devices, context, up)
    move_lin(devices, context, down)
    gripper.release()
    if context is not None:
        context.set_variable("held_lens", 0)
    gripper_wait(context, "gripper_open_wait_s")
    side_up, side_down = slot_side_poses(devices, context, slot)
    if side_down != down:
        move_lin(devices, context, side_down)            # slide off the lens
    move_lin(devices, context, side_up)
    return slot


# Where calibration's centring last put the lens (a robot pose, TRF in WRF),
# for the task run that found it: PROD's later cycles start there instead of
# at align_pose, so they don't recentre again. Keyed on the running task, so
# a new PROD run (or any other task) starts from align_pose again.
_centred_start = {"run": None, "pose": None}


def _run_key(context):
    """The running task (one PROD run = one task, over all its cycles); the
    context itself when there is no task binding (tests)."""
    flags = getattr(context, "_task_flags", None)
    return flags[0] if flags else context


def centred_start_pose(context) -> Optional[list[float]]:
    """The centred start pose found earlier in this task run, or None."""
    if context is not None and _centred_start["run"] is _run_key(context):
        return list(_centred_start["pose"])
    return None


def _remember_centred_start(devices: Dict, context, start, cal) -> None:
    """If calibration's centring moved the lens (cal.lens.origin, tool frame,
    from *start*), remember start + that move as this run's start pose."""
    origin = np.asarray(getattr(cal.lens, "origin", np.zeros(3)), float)
    if context is None or start is None or np.linalg.norm(origin) < 1e-3:
        return
    pose = list(start)
    pose[:3] = (np.asarray(start[:3], float) + _euler_matrix(*start[3:6]) @ origin).tolist()
    _centred_start.update(run=_run_key(context), pose=[round(float(v), 4) for v in pose])
    off = offset_from_align(devices, pose)
    where = "" if off is None else (f" ({off[0]:+.3f}, {off[1]:+.3f}, {off[2]:+.3f} mm "
                                    f"from align_pose)")
    try:
        _vision(devices).logger.info(f"beam recentred / resized: later lenses in this run "
                                     f"start at that pose{where}")
    except Exception:
        pass


def go_to_beam(devices: Dict, context, use_centred: bool = False) -> None:
    """The lens into the beam, at the alignment start pose: align_pose, or
    (use_centred, PROD) the centred pose an earlier calibration of this run
    found, if any."""
    if not held_lens(context):
        raise CellError("no lens in the gripper: use Pick up first")
    setup_motion(devices, context)
    pose = centred_start_pose(context) if use_centred else None
    move_lin(devices, context, pose or robot_var(devices, "align_pose"))


def advance_slot(context) -> int:
    """next_slot += 1, wrapping n_slots -> 1. Returns the new value."""
    n = int(param(context, "n_slots"))
    nxt = int(context.get_variable("next_slot", 1)) % n + 1
    context.set_variable("next_slot", nxt)
    return nxt


# Slots skipped for the rest of a PROD run (no lens found there). Keyed on
# the running task like _centred_start: a new PROD run starts with none.
_skipped_slots = {"run": None, "slots": set()}


def skipped_slots(context) -> set:
    """The slots skipped in this task run (empty for a new run)."""
    if context is not None and _skipped_slots["run"] is _run_key(context):
        return set(_skipped_slots["slots"])
    return set()


def skip_slot(context, slot: int) -> None:
    """Skip *slot* for the rest of this task run."""
    if context is None:
        return
    key = _run_key(context)
    if _skipped_slots["run"] is not key:
        _skipped_slots.update(run=key, slots=set())
    _skipped_slots["slots"].add(int(slot))


def next_unskipped_slot(context) -> int:
    """next_slot, advanced past the slots skipped in this run. CellError if
    every slot is skipped."""
    n = int(param(context, "n_slots"))
    skipped = skipped_slots(context)
    for _ in range(n):
        slot = int(context.get_variable("next_slot", 1))
        if slot not in skipped:
            return slot
        advance_slot(context)
    raise CellError(f"no lens found in any of the {n} slots in this run (skipped: "
                    f"{sorted(skipped)})")


# ---------------------------------------------------------------------------
# Vision / alignment
# ---------------------------------------------------------------------------
def _vision(devices: Dict):
    vision = devices[VISION]
    if not getattr(vision, "running", True):
        raise CellError(f"the '{VISION}' analysis is stopped: start it (Settings > Devices, "
                        f"analysis_running) or set autostart: true")
    return vision


def wait_frames(devices: Dict, n: int = 2, timeout: float = 5.0) -> None:
    """Let *n* new results through, so a change made with enable_targets() & co. shows."""
    vision = devices[VISION]
    for _ in range(n):
        vision.wait_for_result(timeout=timeout)


def set_targets(devices: Dict, on: Optional[bool]) -> None:
    """Targets on / off on the display and in the data (None: back to the targets_enabled param)."""
    beam_analysis.enable_targets(on)
    try:
        wait_frames(devices)
    except Exception:
        pass   # display only; align() checks the data itself


def align_config(context, n_targets: Optional[int] = None) -> AlignConfig:
    z = float(param(context, "z_limit_mm"))
    n = int(param(context, "n_targets")) if n_targets is None else int(n_targets)
    return AlignConfig(
        z_limits_mm=(-z, z),
        z_scan_mm=float(param(context, "z_scan_mm")) or None,   # 0: the whole z range
        n_targets=n if n > 0 else None,
        max_dz_mm=float(param(context, "max_dz_mm")),
        max_step_mm=float(param(context, "max_step_mm")),
        cal_step_mm=float(param(context, "cal_step_mm")),
        target_timeout_s=float(param(context, "target_timeout_s")),
        start_d_um=float(param(context, "start_beam_diameter_um")) or None,
        start_d_tolerance_um=float(param(context, "start_beam_tolerance_um")),
        sized_z_limits_mm=(-z, z),      # sized start reached: z_limit_mm around it
        lateral_cal_file=None,          # lenses are swapped: always measure the held one
    )


def _flags(context):
    if context is None:
        return None, None
    return context.abort_requested, context.stop_requested


def step(context, name):
    if context is None:
        import contextlib
        return contextlib.nullcontext()
    return context.step(name)


def log_start_beam(devices: Dict, context) -> Optional[float]:
    """One log line: which slot's lens, and the beam it gives at the start pose
    (averaged over a few frames): diameter, ellipticity, brightness. Returns
    the median diameter (um), None if no beam was found."""
    vision = _vision(devices)
    rows = []
    try:
        res = vision.wait_for_result(timeout=5.0)
        for _ in range(5):
            res = vision.wait_for_result(after_seq=res["seq"], timeout=5.0)
            d = res["data"]
            if d.get("found"):
                rows.append((d.get("raw_diameter_um", d.get("diameter_um")),
                             d.get("ellipticity"), d.get("peak"), d.get("saturated")))
    except Exception:
        pass
    slot = held_lens(context)
    if not rows:
        vision.logger.warning(f"Lens from slot {slot}: no beam at the start pose")
        return None
    a = np.array([r[:3] for r in rows], float)
    vision.logger.info(
        f"Lens from slot {slot} at the start pose: diameter {np.median(a[:, 0]):.0f} um, "
        f"ellipticity {np.median(a[:, 1]):.2f}, peak {np.median(a[:, 2]):.0f} counts"
        + (", SATURATED" if any(r[3] for r in rows) else ""))
    return float(np.median(a[:, 0]))


def run_calibration(devices: Dict, context, cfg: Optional[AlignConfig] = None):
    """calibrate() on the held lens (targets hidden meanwhile). The lens ends with the beam centred.

    Also ends the frozen logo display: the live view is back for calibration.
    """
    vision = _vision(devices)
    abort, _ = _flags(context)
    cfg = cfg or align_config(context)
    beam_analysis.clear_trace()
    set_targets(devices, False)
    get_data = lambda: (vision.last_result() or {}).get("data")   # noqa: E731
    d_start = log_start_beam(devices, context)
    no_lens = float(param(context, "no_lens_diameter_um"))
    if no_lens > 0 and d_start is not None and d_start > no_lens:
        raise NoLensError(f"no lens in the beam (slot {held_lens(context)}): the beam is "
                          f"{d_start:.0f} um at the start pose, over no_lens_diameter_um "
                          f"({no_lens:.0f} um)")
    start = current_pose(devices)
    start_offset = offset_from_align(devices, start) if start is not None else None
    if start_offset is not None and abs(start_offset[2]) > 1e-4:
        # z_limit_mm is about align_pose: the lens starts elsewhere in z (a pose
        # sized earlier in this run), so its limits relative to here move.
        # Only for a start at the beam, inside that z window; otherwise the
        # limits stay relative to the start (as before), with a warning.
        zs = float(start_offset[2])
        lo, hi = cfg.z_limits_mm
        if np.hypot(start_offset[0], start_offset[1]) <= 10.0 and lo <= zs <= hi:
            cfg = dataclasses.replace(cfg, z_limits_mm=(lo - zs, hi - zs))
        else:
            vision.logger.warning(
                f"calibration starts {start_offset[0]:+.2f}, {start_offset[1]:+.2f}, "
                f"{zs:+.2f} mm from align_pose (not at the beam): z limits are taken "
                f"relative to here")
            start_offset = None
    set_speed(devices, context, "beam")       # every move from here is in front of the camera
    cal = calibrate(get_data, MecademicLensRobot(devices[ROBOT], "trf"), cfg,
                    log=vision.logger.info, should_abort=abort)
    _remember_centred_start(devices, context, start, cal)
    z0 = None
    if start_offset is not None:
        z0 = float(start_offset[2] + getattr(cal.lens, "origin", np.zeros(3))[2])
    publish_calibration(context, cal, beam_centre_path(cal, get_data(), start_offset), z0)
    return cal


def run_alignment(devices: Dict, context, n_targets: Optional[int] = None):
    """Calibrate the held lens, then align it onto n_targets targets. Returns align()'s summary.

    Opens the "Calibrate" and "Align" steps. Targets are hidden again when it
    ends, however it ends. Counters: targets_completed (+ the ones done).
    """
    vision = _vision(devices)
    abort, stop = _flags(context)
    cfg = align_config(context, n_targets)
    get_data = lambda: (vision.last_result() or {}).get("data")   # noqa: E731
    lens_robot = MecademicLensRobot(devices[ROBOT], "trf")
    try:
        with step(context, "Calibrate"):
            cal = run_calibration(devices, context, cfg)
        with step(context, "Align"):
            beam_analysis.enable_targets(True)
            wait_frames(devices)
            if ((vision.last_result() or {}).get("data") or {}).get("target", {}).get("done"):
                beam_analysis.reset_targets()     # a finished sequence (target_count) starts over
                wait_frames(devices)
            # cal's z limits are relative to where it started (maybe not align_pose)
            acfg = dataclasses.replace(cfg, z_limits_mm=tuple(cal.z_limits_mm))
            summary = align(get_data, lens_robot, cal, acfg, log=vision.logger.info,
                            should_abort=abort, should_stop=stop)
        beam_analysis.enable_targets(False)
        if bool(param(context, "draw_logo")) and not (stop is not None and stop()):
            with step(context, "Draw logo"):
                try:
                    draw_logo(devices, context, cal, cfg)
                except AlignAborted:
                    raise
                except Exception as e:   # the show must not cost the lens: it is still returned
                    beam_analysis.clear_trace()
                    vision.logger.warning(f"Logo not drawn: {e}")
    finally:
        beam_analysis.enable_targets(False)
        if beam_analysis.trace_state() == "on":
            beam_analysis.clear_trace()          # interrupted mid-logo: back to live

    done = [t for t in summary.targets if not t.timed_out]
    if context is not None:
        context.set_variable("targets_completed",
                             int(context.get_variable("targets_completed", 0)) + len(done))
        context.publish("alignment", {
            "lens": held_lens(context),
            "stopped_because": summary.stopped_because,
            "targets": len(done),
            "moves_per_target": [t.moves for t in done],
            "reachable_radii_um": (None if summary.reachable_radii_um is None
                                   else [round(r) for r in summary.reachable_radii_um]),
        })
    return summary


# ---------------------------------------------------------------------------
# The logo: the beam draws the Mecademic M on the long-exposure display
# ---------------------------------------------------------------------------
def logo_waypoints_um(data: dict, params: dict, width_frac: float) -> np.ndarray:
    """The M's corners in camera um (data coordinates), centred in the active area.

    Upright on screen: with flip_y (the default) data y increases upward on
    the display, so the peaks get the larger y; without it, the smaller.
    """
    pixel = float(params.get("pixel_size_um", beam_analysis.PIXEL_SIZE_UM))
    x0, y0, w, h = (float(v) for v in data["area_px"])
    cx, cy = (x0 + w / 2) * pixel, (y0 + h / 2) * pixel
    width = width_frac * w * pixel
    height = width / LOGO_ASPECT
    if height > width_frac * h * pixel:                  # a tall-and-narrow area
        height = width_frac * h * pixel
        width = height * LOGO_ASPECT
    up = 1.0 if params.get("flip_y", True) else -1.0
    return np.array([[cx + (u - 0.5) * width, cy + up * (v - 0.5) * height] for u, v in LOGO_M])


def logo_max_width_frac(data: dict, params: dict, spot_um: float, margin: float = 0.95) -> float:
    """Largest logo_width_frac for which the whole M, drawn with a spot of
    spot_um, stays inside the active area (margin: fraction of it used)."""
    pixel = float(params.get("pixel_size_um", beam_analysis.PIXEL_SIZE_UM))
    _, _, w, h = (float(v) for v in data["area_px"])
    w_um, h_um = w * pixel, h * pixel
    width = min(margin * w_um - spot_um, (margin * h_um - spot_um) * LOGO_ASPECT)
    return max(0.0, width / w_um)


def draw_logo(devices: Dict, context, cal, cfg: AlignConfig) -> None:
    """After alignment: the beam draws the M, the display keeps it (long
    exposure) and freezes it, until the next calibration clears it.

    The M is planned in camera coordinates and turned into lens moves with
    the lens's own calibration (cal), so it comes out upright whatever the
    robot / camera axes. Its spot size is chosen on the focus curve
    (logo_spot_um, or auto: the logo's line thickness, ~0.146 x the M's width). Each stroke takes
    logo_stroke_s, slow enough for the camera to record a continuous line.
    """
    vision = devices[VISION]
    robot = devices[ROBOT]
    abort, _ = _flags(context)
    log = vision.logger.info
    lens, model = cal.lens, cal.model
    get_data = lambda: (vision.last_result() or {}).get("data")   # noqa: E731
    reader = ResultReader(get_data, cfg, should_abort=abort)
    reader.delay_s = cal.delay_s
    params = getattr(vision, "params", {}) or {}
    zmin, zmax = cal.z_limits_mm

    here = reader.settle()
    if not here.found:
        raise RuntimeError("no beam to draw with")
    frac = float(param(context, "logo_width_frac"))
    pts = logo_waypoints_um(here.data, params, frac)
    width_um = float(np.ptp(pts[:, 0]))

    # spot size: on the focus curve, within what z_limits allow
    z = float(lens.p[2])
    if cal.focus is not None:
        fixed = float(param(context, "logo_spot_um"))
        spot = fixed or width_um * LOGO_STROKE
        # reachable range from the focus curve as it is NOW: alignment added
        # ~30 measured points to it since calibration
        reach = cal.focus.reachable(cal.side, zmin, zmax) or cal.reachable_d_um
        if reach is not None:
            spot = float(np.clip(spot, *reach))
        if not fixed and spot > width_um * LOGO_STROKE * 1.02:
            # the lens can't make a spot that small within z_limits: draw the
            # M bigger (as big as fits the active area with the spot) so the
            # line keeps closer to the logo's proportions
            big = logo_max_width_frac(here.data, params, spot)
            if big > frac:
                frac = min(big, spot / LOGO_STROKE / width_um * frac)
                pts = logo_waypoints_um(here.data, params, frac)
                log(f"  smallest reachable spot {spot:.0f} um: M enlarged to "
                    f"{frac:.2f} of the active area to keep it in proportion")
                width_um = float(np.ptp(pts[:, 0]))
        if spot > width_um * LOGO_STROKE * 1.1:
            log(f"  WARNING: the M's line will be {spot / width_um / LOGO_STROKE:.1f}x thicker "
                f"than the logo's: this lens's smallest spot within z_limit_mm is {spot:.0f} um "
                f"(the logo needs {width_um * LOGO_STROKE:.0f} um)")
        z = float(np.clip(cal.focus.z_for(spot, cal.side), zmin, zmax))

    def lens_targets(p_ref, beam_ref):
        return [np.array([*model.xy_for(p_ref, pt - beam_ref, z), z]) for pt in pts]

    # 1. to the start of the M (live display), then re-plan from where the beam really is
    targets = lens_targets(lens.p.copy(), here.xy)
    span = max(float(np.hypot(*(t[:2] - lens.p[:2]))) for t in targets)
    if span > 4 * cfg.max_step_mm:
        raise RuntimeError(f"the M needs {span:.1f} mm of lens travel; reduce logo_width_frac")
    lens.go(targets[0])
    start = reader.settle(n=cfg.cal_frames)
    if not start.found:
        raise RuntimeError("beam lost at the start of the M")
    # the spot really has the planned size? Near focus the curve is steep, so
    # a small z error changes it a lot: measure and correct z (up to 3 times)
    for _ in range(3):
        if cal.focus is None or start.d is None or abs(start.d - spot) <= max(0.03 * spot, 5.0):
            break
        dz = cal.focus.z_for(spot, cal.side) - cal.focus.z_for(start.d, cal.side)
        z = float(np.clip(z + dz, zmin, zmax))
        lens.go(lens_targets(lens.p.copy(), start.xy)[0])
        start = reader.settle(n=cfg.cal_frames)
        if not start.found:
            raise RuntimeError("beam lost at the start of the M")
    targets = lens_targets(lens.p.copy(), start.xy)
    lens.go(targets[0])

    # 2. long exposure on, then the strokes, slow
    beam_analysis.start_trace()
    wait_frames(devices, 2)
    stroke_s = max(0.2, float(param(context, "logo_stroke_s")))
    log(f"Drawing the M: {width_um / 1000:.2f} mm wide, spot "
        + (f"~{here.d:.0f} um" if cal.focus is None else
           f"{spot:.0f} um planned, {start.d:.0f} um measured")
        + f" (line / M width {start.d / width_um:.3f}, logo {LOGO_STROKE:.3f}), "
        f"{len(targets) - 1} strokes of {stroke_s:.1f} s")
    try:
        for target in targets[1:]:
            dist = float(np.linalg.norm(target - lens.p))
            robot.api.SetCartLinVel(max(0.01, dist / stroke_s))
            lens.go(target)
    finally:
        robot.api.SetCartLinVel(float(param(context, "beam_lin_vel")))

    # 3. let the camera catch up with the last stroke, then hold the picture
    end = time.monotonic() + 1.25 * cal.delay_s + 0.5
    while time.monotonic() < end:
        check_abort(context)
        time.sleep(0.05)
    beam_analysis.freeze_trace()
    log("The M is drawn; the display holds it until the next calibration.")
