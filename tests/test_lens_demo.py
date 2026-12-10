"""The lens alignment workspace (app_logic/) against a simulated bench.

The bench renders a hard-edged beam disc whose centre follows the lens x/y
(a rotated, scaled map) and whose diameter follows z through a focus curve.
Frames go through the REAL beam_analysis.analyze (edge fit, targets), loaded
the way the cv_process device loads it, so enable_targets() from task code
must reach the same module. The robot and gripper are fakes that record moves.
""" 

import contextlib
import logging
import threading
import time

import numpy as np
import pytest

pytest.importorskip("cv2")

from devices.CVProcessDevice import load_analysis  # noqa: E402

PIXEL_UM = 3.45
H, W = 512, 640
C0_UM = np.array([1100.0, 880.0])                     # beam centre with the lens at the align pose
J_UM_PER_MM = np.array([[350.0, -120.0], [100.0, 380.0]])
D0_UM, K_UM_PER_MM, ZF_MM = 150.0, 150.0, -3.0        # D(z)^2 = D0^2 + K^2 (z - zf)^2

PARAMS = {
    "channel": "max", "pixel_size_um": PIXEL_UM, "detect_snr": 20, "edge_k": 5,
    "display": "none", "targets_enabled": False,
    "target_min_radius_um": 160, "target_max_radius_um": 260,
    "target_tolerance_um": 25, "target_size_tolerance_um": 25, "target_hold_frames": 3,
    "target_seed": 3,
}


class Bench:
    """Lens position (mm, relative to the last absolute MoveLin) -> rendered frame."""

    h, w = H, W
    c0, J, B = C0_UM, J_UM_PER_MM, np.zeros((2, 2))
    a, a2 = np.zeros(2), np.zeros(2)                   # sideways shift per mm / mm^2 of z
    d0, k, zf = D0_UM, K_UM_PER_MM, ZF_MM
    jitter_um = 0.0                                    # per-frame centre scatter (vibration)
    align_offset = np.zeros(3)                         # lens (bench mm) at align_pose
    k3 = 0.0                                           # x/y not quite linear: +k3*r^2 per mm^2

    def __init__(self, seed=0):
        self.lens = np.zeros(3)
        self.drawn = []                       # beam centres (um) rendered while a trace is on
        self.lock = threading.Lock()
        self.rng = np.random.default_rng(seed)
        yy, xx = np.mgrid[0:self.h, 0:self.w]
        self.xx, self.yy = xx * PIXEL_UM, yy * PIXEL_UM

    def centre(self, p):
        x, y, z = p
        q = np.array([x, y]) * (1.0 + self.k3 * (x * x + y * y))
        return self.c0 + (self.J + z * self.B) @ q + self.a * z + self.a2 * z * z

    def frame(self):
        with self.lock:
            p = self.lens.copy()
        c = self.centre(p) + self.rng.normal(0, self.jitter_um, 2) * (self.jitter_um > 0)
        d = np.sqrt(self.d0 ** 2 + (self.k * (p[2] - self.zf)) ** 2)
        from app_logic import beam_analysis
        if beam_analysis.trace_state() == "on":
            self.drawn.append(c.copy())
        inside = (self.xx - c[0]) ** 2 + (self.yy - c[1]) ** 2 <= (d / 2) ** 2
        img = 10.0 + self.rng.normal(0, 2, (self.h, self.w)) + inside * (90.0 + 0.05 * (self.xx - c[0]))
        img = np.clip(img, 0, 255).astype(np.uint8)
        return np.dstack([img, img, img])


class RigBench(Bench):
    """Closer to the real rig's logs: ~630 um/mm, axes rotated 180 deg, x/y
    sensitivity changing 2.5 %/mm of z and slightly with distance from the
    start (lens not quite linear), the beam drifting sideways with z
    (slightly curved), focus 10 mm below the start (43 um of diameter per mm),
    a few um of frame-to-frame scatter, targets reached with z moves of up to
    +/-5 mm. What calibration doesn't probe (x/y beyond +/-1 mm, z beyond
    +/-1 mm) is what made fresh lenses need second moves on the rig."""
    h, w = 640, 800
    c0 = np.array([1380.0, 1100.0])
    J = np.array([[-630.0, 3.0], [-2.0, -635.0]])
    B = 0.025 * J
    a, a2 = np.array([-6.0, 6.0]), np.array([2.5, -2.0])
    d0, k, zf = 50.0, 43.0, -10.0
    jitter_um = 3.0
    k3 = 0.008                                         # 3 % more beam shift per mm at 2 mm out


RIG_PARAMS = {**PARAMS, "target_min_radius_um": 140, "target_max_radius_um": 300,
              "target_tolerance_um": 50, "target_size_tolerance_um": 30,
              "target_hold_frames": 5}


#: What the robot program "init" sets (robot variables read by lens_cell).
ROBOT_INIT_VARS = {
    "trf": [0.0, 0.0, 83.0, 90.0, 0.0, 0.0],
    "slot1_pose": [9.169599, 200.34877, 10.43849, -89.999994, -90.0, 0.0],
    "slot1_pose_up": [9.169599, 200.34877, 40.313489, -89.999994, -90.0, 0.0],
    "slot_pitch": [8.333, 0.0, 0.0, 0.0, 0.0, 0.0],
    "align_pose": [16.619713, 112.256849, 104.758734, 179.999937, -89.733337, -90.000077],
    "park_pose": [],
}


class FakeVariables:
    """robot.api.variables: attribute access to robot variables (set by programs)."""


class FakeRobotApi:
    def __init__(self, bench, init_vars=None):
        self.bench = bench
        self.init_vars = dict(ROBOT_INIT_VARS if init_vars is None else init_vars)
        self.variables = FakeVariables()
        self.programs = []                    # names passed to StartProgram
        self.moves = []                       # ("lin", pose) / ("rel", (dx, dy, dz))
        self.pose = [0.0] * 6
        self.vel = 25.0                       # mm/s: relative moves take time, as on the robot
        self.acc = 25.0
        self.speeds = []                      # (kind, vel, acc) of every move, as moves

    def MoveLin(self, *p):
        self.moves.append(("lin", list(p)))
        self.speeds.append(("lin", self.vel, self.acc))
        self.pose = list(p)
        # near align_pose the lens lands where the pose says (bench.align_offset
        # at align_pose, tool frame); elsewhere (slots) it doesn't matter
        from app_logic.lens_cell import _euler_matrix
        align = np.array(self.init_vars.get("align_pose") or [0.0] * 6, float)
        off = _euler_matrix(*align[3:]).T @ (np.array(p[:3], float) - align[:3])
        with self.bench.lock:
            self.bench.lens[:] = self.bench.align_offset + (off if np.linalg.norm(off) < 10 else 0.0)

    def MoveLinRelTrf(self, dx, dy, dz, *_):
        self.moves.append(("rel", (dx, dy, dz)))
        self.speeds.append(("rel", self.vel, self.acc))
        d = np.array([dx, dy, dz], float)
        with self.bench.lock:
            start = self.bench.lens.copy()
        duration = float(np.linalg.norm(d)) / self.vel
        t0 = time.monotonic()
        while (f := (time.monotonic() - t0) / duration if duration > 0 else 1.0) < 1.0:
            with self.bench.lock:
                self.bench.lens[:] = start + f * d
            time.sleep(0.005)
        with self.bench.lock:
            self.bench.lens[:] = start + d

    def StartProgram(self, name, timeout=None):
        self.programs.append(name)
        if name == "init":
            for k, v in self.init_vars.items():
                setattr(self.variables, k, v)

    def GetRtTargetCartPos(self):
        return list(self.pose)

    def MoveJoints(self, *j):
        self.moves.append(("joints", list(j)))

    def SetTrf(self, *a): pass
    def SetCartLinVel(self, v): self.vel = float(v)
    def SetCartAcc(self, v): self.acc = float(v)
    def WaitIdle(self, *a, **k): pass


class FakeDevice:
    def __init__(self, name, api=None):
        self.device_id = name
        self.api = api
        self.logger = logging.getLogger(f"test.lens.{name}")
        self.calls = []

    def grip(self): self.calls.append("grip")
    def release(self): self.calls.append("release")


class FakeVision(FakeDevice):
    """What the tasks use of CVProcessDevice, running the real analysis on bench frames."""

    def __init__(self, bench, params=None):
        super().__init__("vision")
        self.analyze = load_analysis("beam_analysis:analyze")
        self.bench = bench
        self.params = dict(params or PARAMS)
        self.cond = threading.Condition()
        self.result = None
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        seq = 0
        while self.running:
            out = self.analyze(self.bench.frame(), self.params)
            seq += 1
            with self.cond:
                self.result = {"seq": seq, "ok": out.ok, "data": out.data, "analysis_ms": 1.0,
                               "image": out.image}
                self.cond.notify_all()
            time.sleep(0.01)

    def last_result(self):
        return self.result

    def wait_for_result(self, after_seq=None, timeout=5.0):
        with self.cond:
            after = self.result["seq"] if (after_seq is None and self.result) else (after_seq or 0)
            ok = self.cond.wait_for(lambda: self.result and self.result["seq"] > after, timeout)
            if not ok:
                raise TimeoutError("no result")
            return dict(self.result)

    def analyze_once(self, timeout=5.0):
        return self.wait_for_result(timeout=timeout)


class FakeContext:
    def __init__(self, params=None, variables=None, abort=lambda: False, stop=lambda: False):
        self.params = dict(params or {})
        self.variables = {"held_lens": 0, "next_slot": 1, "lenses_aligned": 0,
                          "targets_completed": 0, **(variables or {})}
        self.published = {}
        self.steps = []
        self._abort, self._stop = abort, stop

    def get_param(self, name, default=None): return self.params.get(name, default)
    def get_variable(self, name, default=None): return self.variables.get(name, default)
    def set_variable(self, name, value): self.variables[name] = value
    def publish(self, channel, value): self.published[channel] = value
    def abort_requested(self): return self._abort()
    def stop_requested(self): return self._stop()

    @contextlib.contextmanager
    def step(self, name):
        self.steps.append(name)
        yield


FAST = {"gripper_open_wait_s": 0.0, "gripper_close_wait_s": 0.0, "n_targets": 2,
        "z_limit_mm": 3.0, "z_scan_mm": 1.0, "cal_step_mm": 0.5, "target_timeout_s": 30.0,
        "draw_logo": False}
RIG = {**FAST, "z_limit_mm": 5.0, "max_dz_mm": 10.0, "cal_step_mm": 1.0}


def _make_cell(params=None, bench=None):
    from app_logic import beam_analysis
    beam_analysis.reset()
    bench = bench or Bench()
    robot = FakeDevice("robot", FakeRobotApi(bench))
    vision = FakeVision(bench, params)
    devices = {"robot": robot, "gripper": FakeDevice("gripper"), "vision": vision}
    vision.wait_for_result(timeout=10)
    return devices


def _stop_cell(devices):
    from app_logic import beam_analysis
    devices["vision"].running = False
    devices["vision"].thread.join(2)
    beam_analysis.reset()


@pytest.fixture
def cell():
    devices = _make_cell()
    yield devices
    _stop_cell(devices)


@pytest.fixture
def display_cell():
    """As cell, with the enhanced display rendered (the long exposure needs it)."""
    devices = _make_cell({**PARAMS, "display": "enhanced", "display_width": 320})
    yield devices
    _stop_cell(devices)


def test_task_code_and_device_share_beam_analysis():
    from app_logic import beam_analysis, lens_cell
    assert load_analysis("beam_analysis:analyze") is beam_analysis.analyze
    assert lens_cell.beam_analysis is beam_analysis


def _robot_only(init_vars=None):
    api = FakeRobotApi(Bench(), init_vars)
    return {"robot": FakeDevice("robot", api)}, api


def test_slot_poses_come_from_the_robot_init_program():
    from app_logic import lens_cell
    devices, api = _robot_only()
    up1, down1 = lens_cell.slot_poses(devices, None, 1)
    assert api.programs == ["init"]                      # run before the variables are read
    up3, down3 = lens_cell.slot_poses(devices, None, 3)
    assert down1 == ROBOT_INIT_VARS["slot1_pose"]        # slot1_pose is the DOWN pose
    assert down3[0] == pytest.approx(down1[0] + 2 * 8.333) and down3[1:] == down1[1:]
    assert up1 == ROBOT_INIT_VARS["slot1_pose_up"]
    assert up3[2] == pytest.approx(40.313489) and up3[:2] == down3[:2]
    assert lens_cell.park_pose(devices, None) == up1     # park_pose not set: above slot 1
    with pytest.raises(lens_cell.CellError):
        lens_cell.slot_poses(devices, None, 5)


def test_slot_pitch_is_a_pose_offset_in_any_direction():
    from app_logic import lens_cell
    devices, _ = _robot_only({**ROBOT_INIT_VARS, "slot_pitch": [0.0, -8.333, 0.0, 0.0, 0.0, 90.0],
                              "park_pose": [1, 2, 3, 4, 5, 6]})
    up1, down1 = lens_cell.slot_poses(devices, None, 1)
    up2, down2 = lens_cell.slot_poses(devices, None, 2)
    assert down2[1] == pytest.approx(down1[1] - 8.333) and down2[0] == down1[0]
    assert down2[5] == pytest.approx(down1[5] + 90.0)
    assert up2[1] == pytest.approx(up1[1] - 8.333) and up2[5] == pytest.approx(up1[5] + 90.0)
    assert lens_cell.park_pose(devices, None) == [1, 2, 3, 4, 5, 6]


def _pick_place_moves(init_vars):
    from app_logic import lens_cell
    devices, api = _robot_only(init_vars)
    devices["gripper"] = FakeDevice("gripper")
    ctx = FakeContext(FAST)
    lens_cell.pick(devices, ctx, 2)
    picked = [m[1] for m in api.moves]
    api.moves.clear()
    lens_cell.place(devices, ctx)
    placed = [m[1] for m in api.moves]
    up, down = lens_cell.slot_poses(devices, ctx, 2)
    return picked, placed, up, down, devices["gripper"].calls


def test_pick_and_place_slide_sideways_by_slot_sideways_dist():
    side = [0.0, 3.0, 0.0, 0.0, 0.0, 0.0]
    picked, placed, up, down, calls = _pick_place_moves(
        {**ROBOT_INIT_VARS, "slot_sideways_dist": side})
    beside = lambda p: [v - s for v, s in zip(p, side)]
    # pick: down beside the lens, slide onto it, (close), straight up
    assert picked == [beside(up), beside(down), down, up]
    # place: straight down, (open), slide off the lens, straight up
    assert placed == [up, down, beside(down), beside(up)]
    assert calls == ["release", "grip", "release"]


@pytest.mark.parametrize("side", [None, [], [0, 0, 0, 0, 0, 0]])
def test_pick_and_place_without_slot_sideways_dist_go_straight(side):
    vars_ = dict(ROBOT_INIT_VARS)
    if side is not None:
        vars_["slot_sideways_dist"] = side
    picked, placed, up, down, _ = _pick_place_moves(vars_)
    assert picked == [up, down, up] and placed == [up, down, up]


def test_a_missing_robot_variable_is_reported():
    from app_logic import lens_cell
    devices, _ = _robot_only({k: v for k, v in ROBOT_INIT_VARS.items() if k != "slot1_pose_up"})
    with pytest.raises(lens_cell.CellError, match="slot1_pose_up"):
        lens_cell.load_robot_vars(devices)


def test_prod_cycle_aligns_one_lens_and_puts_it_back(cell):
    from app_logic.prod import prod_cycle
    ctx = FakeContext(FAST)
    prod_cycle(cell, ctx)

    assert ctx.steps == ["Pick lens", "Move to beam", "Calibrate", "Align", "Return lens"]
    summary = ctx.published["alignment"]
    assert summary["stopped_because"] == "2 targets completed", summary
    assert summary["targets"] == 2
    assert max(summary["moves_per_target"]) <= 3, summary
    assert ctx.variables == {"held_lens": 0, "next_slot": 2, "lenses_aligned": 1,
                             "targets_completed": 2}
    assert cell["gripper"].calls == ["release", "grip", "release"]
    # custom view: the cell's poses and the lens's focus curve
    geo = ctx.published["cell_geometry"]
    assert geo["align_pose"] == ROBOT_INIT_VARS["align_pose"] and geo["n_slots"] == 4
    assert [s["slot"] for s in geo["slots"]] == [1, 2, 3, 4]
    cal = ctx.published["lens_calibration"]
    assert cal["lens"] == 1 and cal["z_limits_mm"] == [-3.0, 3.0] and len(cal["points"]) >= 5
    assert cal["um_per_mm"] > 0
    # targets hidden again afterwards
    cell["vision"].wait_for_result()
    cell["vision"].wait_for_result()
    assert cell["vision"].last_result()["data"]["target"]["enabled"] is False


def test_transfers_and_moves_in_front_of_the_camera_use_their_own_speeds(cell):
    """cart_lin_vel / cart_acc: pick, to the beam, place. beam_lin_vel /
    beam_acc: every calibration / alignment move (the relative ones)."""
    from app_logic.prod import prod_cycle
    ctx = FakeContext({**FAST, "cart_lin_vel": 60.0, "cart_acc": 40.0,
                       "beam_lin_vel": 20.0, "beam_acc": 10.0})
    prod_cycle(cell, ctx)
    speeds = cell["robot"].api.speeds
    lin = {(v, a) for k, v, a in speeds if k == "lin"}
    rel = {(v, a) for k, v, a in speeds if k == "rel"}
    assert lin == {(60.0, 40.0)}, lin
    assert rel == {(20.0, 10.0)}, rel
    assert ctx.published["alignment"]["targets"] == 2


def test_prod_refuses_while_a_lens_is_held(cell):
    from app_logic import lens_cell
    from app_logic.prod import prod_cycle
    with pytest.raises(lens_cell.CellError, match="Drop off"):
        prod_cycle(cell, FakeContext(FAST, {"held_lens": 2}))
    assert cell["robot"].api.moves == []


def test_abort_sends_no_further_move(cell):
    from app_logic import lens_cell
    from app_logic.prod import prod_cycle
    api = cell["robot"].api
    limit = 8                                   # abort after the 8th move (mid-calibration)
    ctx = FakeContext(FAST, abort=lambda: len(api.moves) >= limit)
    with pytest.raises(lens_cell.AlignAborted):
        prod_cycle(cell, ctx)
    time.sleep(0.2)
    assert len(api.moves) == limit
    assert ctx.variables["held_lens"] == 1      # still in the gripper: HOME parks, Drop off returns it


def test_stop_ends_alignment_and_still_returns_the_lens(cell):
    from app_logic.prod import prod_cycle
    ctx = FakeContext(FAST)
    ctx._stop = lambda: "Align" in ctx.steps    # STOP pressed once alignment starts
    prod_cycle(cell, ctx)
    assert ctx.published["alignment"]["stopped_because"] == "stop requested"
    assert ctx.variables["held_lens"] == 0 and ctx.variables["next_slot"] == 2


def test_home_parks_straight_up_first(cell):
    from app_logic import lens_cell
    from app_logic.home import home
    api = cell["robot"].api
    api.pose = [30.0, 150.0, 12.0, -90.0, -90.0, 0.0]        # low, e.g. aborted inside the holder
    home(cell, FakeContext(FAST))
    park = lens_cell.park_pose(cell, None)
    assert api.moves == [("lin", [30.0, 150.0, park[2], -90.0, -90.0, 0.0]), ("lin", park)]


SHIPMENT_JOINTS = [0.0, -60.0, 60.0, 0.0, 0.0, 0.0]


def test_shipment_parks_then_moves_joints_to_the_shipment_robot_variable():
    """SHIPMENT: straight up to the park height (if lower), the park pose, then
    MoveJoints to the robot variable "shipment"; the gripper opens (no lens held)."""
    from app_logic import lens_cell
    from app_logic.shipment import shipment
    devices, api = _robot_only({**ROBOT_INIT_VARS, "shipment": SHIPMENT_JOINTS})
    devices["gripper"] = FakeDevice("gripper")
    api.pose = [30.0, 150.0, 12.0, -90.0, -90.0, 0.0]
    ctx = FakeContext(FAST)
    shipment(devices, ctx)
    park = lens_cell.park_pose(devices, None)
    assert api.moves == [("lin", [30.0, 150.0, park[2], -90.0, -90.0, 0.0]), ("lin", park),
                         ("joints", SHIPMENT_JOINTS)]
    assert devices["gripper"].calls == ["release"]
    assert ctx.steps == ["Set up motion", "Move to shipment pose", "Open gripper"]


def test_shipment_without_the_robot_variable_is_a_fault():
    from app_logic import lens_cell
    from app_logic.shipment import shipment
    devices, api = _robot_only()                        # no "shipment" variable
    devices["gripper"] = FakeDevice("gripper")
    with pytest.raises(lens_cell.CellError, match="'shipment' is not set"):
        shipment(devices, FakeContext(FAST))
    assert api.moves == [] and devices["gripper"].calls == []


def _dist_to_polyline(p, pts):
    best = np.inf
    for a, b in zip(pts[:-1], pts[1:]):
        t = np.clip(np.dot(p - a, b - a) / max(np.dot(b - a, b - a), 1e-12), 0, 1)
        best = min(best, float(np.hypot(*(p - (a + t * (b - a))))))
    return best


def test_after_alignment_the_beam_draws_the_m_and_the_display_holds_it(display_cell, monkeypatch):
    from app_logic import beam_analysis, lens_cell
    from app_logic.prod import prod_cycle
    cell = display_cell
    bench, vision = cell["vision"].bench, cell["vision"]
    ctx = FakeContext({**FAST, "draw_logo": True, "logo_stroke_s": 0.8, "n_targets": 1})
    prod_cycle(cell, ctx)
    assert ctx.steps == ["Pick lens", "Move to beam", "Calibrate", "Align", "Draw logo", "Return lens"]
    assert beam_analysis.trace_state() == "frozen"

    # the beam went along the M, upright (peaks at larger data y with flip_y), corner to corner
    data = vision.last_result()["data"]
    pts = lens_cell.logo_waypoints_um(data, vision.params, 0.6)
    assert pts[1][1] > pts[0][1] and pts[2][1] < pts[1][1]
    drawn = np.array(bench.drawn)
    assert len(drawn) > 40, len(drawn)                       # a line, not 5 dots (~15 frames per stroke)
    for corner in pts:
        assert min(np.hypot(*(drawn - corner).T)) < 40, corner
    off = max(_dist_to_polyline(p, pts) for p in drawn)
    assert off < 60, off                                     # never strays off the M

    # the display holds the M while the lens is returned and frames keep coming
    held = vision.wait_for_result()["image"]
    for _ in range(3):
        assert vision.wait_for_result()["image"] is held
    assert vision.last_result()["data"]["trace"] == "frozen"
    import os
    if os.environ.get("LENS_LOGO_PNG"):
        import cv2
        cv2.imwrite(os.environ["LENS_LOGO_PNG"], held[..., ::-1])

    # the next calibration goes back to the live display before it starts
    seen = []

    def fake_calibrate(*a, **k):
        seen.append(beam_analysis.trace_state())
        raise RuntimeError("stop here")
    monkeypatch.setattr(lens_cell, "calibrate", fake_calibrate)
    with pytest.raises(RuntimeError, match="stop here"):
        lens_cell.run_calibration(cell, FakeContext(FAST))
    assert seen == [None]


def test_rig_like_bench_one_move_per_target_from_the_first_target():
    """A fresh lens on a bench like the rig (z coupling over +/-5 mm, x/y map
    not quite linear): calibration measures the range alignment uses, so even
    the first targets take one move (the old +/-1 mm calibration: 4 of 90
    targets on this bench needed a second one, mostly on fresh lenses)."""
    from app_logic import lens_cell
    cell = _make_cell({**RIG_PARAMS, "target_seed": 7}, RigBench(7))
    try:
        summary = lens_cell.run_alignment(cell, FakeContext({**RIG, "n_targets": 10,
                                                             "z_scan_mm": 0.0}))
    finally:
        _stop_cell(cell)
    moves = [t.moves for t in summary.targets]
    assert summary.stopped_because == "10 targets completed", summary.stopped_because
    assert sum(m == 1 for m in moves) >= 9, moves
    # the z coupling was measured over the whole range: the lens went to both ends
    zs = np.cumsum([m[1][2] for m in cell["robot"].api.moves if m[0] == "rel"])
    assert zs.min() <= -3.9 and zs.max() >= 3.9


def test_lens_model_fits_a_curved_sideways_shift_and_inverts_it():
    from app_logic.beam_alignment import LensModel
    J, B = np.array([[-630.0, 3.0], [-2.0, -635.0]]), 0.025 * np.array([[-630.0, 3.0], [-2.0, -635.0]])
    a, a2 = np.array([-6.0, 6.0]), np.array([2.5, -2.0])

    def f(p):
        return (J + p[2] * B) @ p[:2] + a * p[2] + a2 * p[2] ** 2
    rng = np.random.default_rng(1)
    pts = [np.array([0.0, 0.0, z]) for z in np.linspace(-5, 5, 11)]
    pts += [np.array([x, y, z]) for z in (-4, 0, 4) for x, y in ((1, 0), (-1, 0), (0, 1), (0, -1))]
    rng.shuffle(pts)
    model = LensModel()
    for p0, p1 in zip(pts[:-1], pts[1:]):
        model.add_pair(p0, f(p0), p1, f(p1), refit=False)
    model.fit()
    assert np.allclose(model.theta[:, 5], a2, atol=0.05)
    p0, p1 = np.array([0.3, -0.2, -1.0]), np.array([1.8, 1.1, 4.5])
    xy = model.xy_for(p0, f(p1) - f(p0), p1[2])
    assert np.allclose(xy, p1[:2], atol=1e-3)


def test_saved_calibration_files_from_before_still_load(tmp_path):
    from app_logic.beam_alignment import LensModel
    path = tmp_path / "lens_calibration.json"
    path.write_text('{"J_at_focus": [[600, 0], [0, 600]], "B": [[10, 0], [0, 10]]}')
    model = LensModel().use_saved(str(path), z_focus=-10.0)
    assert np.allclose(model.J_at(-10.0), [[600, 0], [0, 600]]) and model.theta.shape == (2, 6)


def test_open_and_close_gripper_actions_set_held_lens_without_moving(cell):
    from app_logic import manual_actions
    ctx = FakeContext(FAST, {"next_slot": 3})
    manual_actions.close_gripper(cell, ctx)
    assert ctx.variables["held_lens"] == 3
    manual_actions.close_gripper(cell, ctx)                  # already held: kept
    assert ctx.variables["held_lens"] == 3
    manual_actions.open_gripper(cell, ctx)
    assert ctx.variables["held_lens"] == 0
    assert cell["gripper"].calls == ["grip", "grip", "release"]
    assert cell["robot"].api.moves == []
    assert ctx.steps == ["Close gripper", "Close gripper", "Open gripper"]
    assert set(manual_actions.get_manual_actions()) >= {"open_gripper", "close_gripper"}


@pytest.mark.parametrize("opening, calls", [(100.0, ["grip"]), (99.0, ["grip"]),
                                            (0.0, ["release", "grip"]),
                                            (50.0, ["release", "grip"])])
def test_pick_opens_the_gripper_only_if_it_is_not_open(cell, opening, calls):
    from types import SimpleNamespace
    from app_logic import lens_cell
    cell["gripper"].api = SimpleNamespace(position=lambda: opening)
    cell["gripper"].open_position = 100.0
    ctx = FakeContext(FAST)
    lens_cell.pick(cell, ctx, 1)
    assert cell["gripper"].calls == calls
    assert ctx.variables["held_lens"] == 1


def test_save_frames_writes_the_active_area_and_data(cell, monkeypatch, tmp_path):
    import json
    import os
    from app_logic import manual_actions
    vision = cell["vision"]
    vision.last_raw_image = lambda: vision.bench.frame()
    monkeypatch.setattr(os.path, "dirname", lambda p, _d=os.path.dirname: str(tmp_path)
                        if p.endswith("manual_actions.py") else _d(p))
    ctx = FakeContext(FAST)
    manual_actions.save_frames(cell, ctx, n=3)
    files = list((tmp_path / "captures").glob("frames_*.npz"))
    assert len(files) == 1
    z = np.load(files[0])
    assert z["frames"].shape[0] == 3 and z["frames"].ndim == 4
    assert len(json.loads(str(z["data"]))) == 3
    assert ctx.steps == ["Save frames"]


def test_a_thick_spot_gets_the_biggest_m_that_still_fits():
    from app_logic import lens_cell
    data, params = {"area_px": [302, 232, 678, 565]}, {"pixel_size_um": 3.45, "flip_y": True}
    frac = lens_cell.logo_max_width_frac(data, params, 408.0)
    pts = lens_cell.logo_waypoints_um(data, params, frac)
    x0, y0, w, h = (v * 3.45 for v in data["area_px"])
    r = 408.0 / 2
    assert pts[:, 0].min() - r >= x0 and pts[:, 0].max() + r <= x0 + w        # spot inside
    assert pts[:, 1].min() - r >= y0 and pts[:, 1].max() + r <= y0 + h
    assert frac > 0.75                                                       # vs 0.6 default


@pytest.mark.parametrize("bad", [{}, {10: 250}, {8: 360, 9: 380, 10: 400}])
def test_focus_fit_ignores_a_few_wrong_diameters(bad):
    """Rig, Nov 30: every lens changed 45-46 um per mm of z during alignment, but
    ~60 % of calibrations fitted 22-30 um/mm with focus 18-32 mm away (smallest
    reachable spot 320-550 um instead of 40-120 um) - a few wrong diameters
    near focus bent the least-squares fit. Now they are left out."""
    from app_logic.beam_alignment import FocusModel
    z = np.linspace(-7, 7, 11)
    d = np.hypot(40, 46 * (z - 7.6)) + np.random.default_rng(0).normal(0, 2, 11)
    for i, v in bad.items():
        d[i] = v
    f = FocusModel()
    for a, b in zip(z, d):
        f.add(a, b, refit=False)
    f.fit()
    assert 43 < f.k < 50 and 6.5 < f.zf < 8.5, (f.k, f.zf)
    assert abs(f.d_at(0) - 352) < 10
    assert f.reachable(-1, -7, 7)[0] < 130
    assert len(f.outliers) >= len(bad)
    assert abs(f.z_for(300, -1) - (7.6 - np.sqrt(300 ** 2 - 40 ** 2) / 46)) < 0.3


def test_custom_view_locates_the_lens_in_the_tool_frame():
    """Offset from align_pose in its own (tool) frame: a tool-frame move of
    (dx, dy, dz) reads back as (dx, dy, dz) whatever the pose's orientation;
    a pose on a slot's up-down line is "at slot k"."""
    from app_logic import lens_cell
    from app_logic.custom_view import _rotation, lens_location
    devices, _ = _robot_only()
    ctx = FakeContext({"n_slots": 4, "z_limit_mm": 7.0})
    lens_cell.publish_geometry(devices, ctx)
    geo = ctx.published["cell_geometry"]
    align = ROBOT_INIT_VARS["align_pose"]
    R = np.array(_rotation(*align[3:]))
    for d in ([0.4, -1.2, 3.5], [0, 0, -6.9], [2.0, 0.5, 0]):
        pose = list(np.array(align[:3]) + R @ np.array(d)) + align[3:]
        loc = lens_location(pose, geo)
        assert loc["where"] == "beam" and np.allclose(loc["offset_mm"], d, atol=1e-3), loc
    up3, down3 = lens_cell.slot_poses(devices, ctx, 3)
    mid = [(a + b) / 2 for a, b in zip(up3, down3)]
    assert lens_location(mid, geo)["where"] == "slot" and lens_location(mid, geo)["slot"] == 3
    assert lens_location([300, 0, 300, 0, 0, 0], geo)["where"] == "moving"
    assert lens_location(align, None)["where"] == "unknown"


@pytest.mark.parametrize("offset", [(2.2, -1.0, 0.0), (-2.2, 1.6, 0.0)])
def test_calibration_first_brings_an_off_centre_beam_to_the_centre(offset):
    """The lens starts with the beam clipped by the edge of the active area:
    calibrate() first moves it in x/y (z unchanged) until the beam is near the
    centre, then calibrates normally from there."""
    from app_logic import lens_cell
    bench = Bench()
    bench.lens[:] = offset
    cell = _make_cell(bench=bench)
    try:
        first = cell["vision"].wait_for_result(timeout=5)["data"]
        assert first["found"] and first["clipped"]
        cal = lens_cell.run_calibration(cell, FakeContext(FAST))
    finally:
        _stop_cell(cell)
    area = np.array(first["area_px"], float) * PIXEL_UM
    centre = area[:2] + area[2:] / 2
    beam = bench.centre(bench.lens)                   # where the beam really is now
    assert np.hypot(*(beam - centre)) <= 0.1 * area[2:].min()
    assert abs(bench.lens[2] - offset[2]) < 1e-9      # z untouched
    assert np.allclose(cal.lens.p, 0.0)               # calibration starts at the centred pose


@pytest.mark.parametrize("bench_cls, params, offset", [(Bench, None, (2.2, -1.0, 0.0)),
                                                        (RigBench, RIG_PARAMS, (0.4, -0.3, 0.0))])
def test_calibration_publishes_where_the_beam_hits_the_area_centre(bench_cls, params, offset):
    """lens_calibration["beam_centre_mm"] (the custom view's red dot): lens
    x / y, offset from align_pose, that put the beam on the centre of the
    active area, at heights over the z range. The lens starts away from
    the centre (as the robot sees it: at align_pose), so the path is not
    simply align_pose."""
    from app_logic import lens_cell
    bench = bench_cls()
    bench.lens[:] = offset                            # beam off-centre at the align pose
    cell = _make_cell(params, bench=bench)
    try:
        cell["robot"].api.pose = list(ROBOT_INIT_VARS["align_pose"])
        first = cell["vision"].wait_for_result(timeout=5)["data"]
        ctx = FakeContext(FAST)
        lens_cell.run_calibration(cell, ctx)
    finally:
        _stop_cell(cell)
    path = ctx.published["lens_calibration"]["beam_centre_mm"]
    assert path and len(path) == 9
    zs = [p[2] for p in path]
    assert zs[0] == pytest.approx(-3.0) and zs[-1] == pytest.approx(3.0)
    area = np.array(first["area_px"], float) * PIXEL_UM
    centre = area[:2] + area[2:] / 2
    # align_pose is bench.lens == offset; a lens at align_pose + o is at offset + o
    errs = [np.hypot(*(bench.centre(np.array(p) + offset) - centre)) for p in path]
    assert max(errs) < 40.0, errs                     # rig bench: ~26 um at a z end (0.04 mm of lens)
    assert np.hypot(path[4][0] + offset[0], path[4][1] + offset[1]) < 2.0


def test_prod_reuses_the_centred_pose_for_the_rest_of_the_run(monkeypatch):
    """align_pose leaves the beam clipped: the first cycle's calibration
    recentres; the next cycle (same run) goes straight to the centred pose and
    doesn't recentre. A new run (another context) starts from align_pose."""
    from app_logic import lens_cell
    from app_logic.prod import prod_cycle
    origins = []
    real = lens_cell.calibrate

    def spy(*a, **k):
        cal = real(*a, **k)
        origins.append(cal.lens.origin.copy())
        return cal

    monkeypatch.setattr(lens_cell, "calibrate", spy)
    bench = Bench()
    bench.align_offset = np.array([2.2, -1.0, 0.0])
    cell = _make_cell(bench=bench)
    try:
        ctx = FakeContext(FAST)
        prod_cycle(cell, ctx)
        prod_cycle(cell, ctx)
        lins = [m[1] for m in cell["robot"].api.moves if m[0] == "lin"]
        prod_cycle(cell, FakeContext(FAST, {"next_slot": 3}))    # a new PROD run
    finally:
        _stop_cell(cell)
    align = ROBOT_INIT_VARS["align_pose"]
    assert np.hypot(*origins[0][:2]) > 0.5                       # first lens: recentred
    assert np.hypot(*origins[1][:2]) < 1e-9, origins[1]          # second: already centred
    beam_poses = [p for p in lins if np.linalg.norm(np.subtract(p[:3], align[:3])) < 10]
    assert np.allclose(beam_poses[0], align)
    assert not np.allclose(beam_poses[1], align)                 # centred pose
    assert np.hypot(*origins[2][:2]) > 0.5                       # new run: from align_pose


def test_calibration_redoes_a_clipping_step_smaller(caplog):
    """The beam starts near the +x edge (no centring): a full +x calibration
    step clips it, so the step is redone smaller instead of failing; the
    calibration still models the bench."""
    import dataclasses
    from app_logic import lens_cell
    bench = Bench()
    bench.align_offset = np.array([1.77, 0.0, 0.0])      # beam centre ~1720 um of 2208
    cell = _make_cell(bench=bench)
    ctx = FakeContext(FAST)
    cfg = dataclasses.replace(lens_cell.align_config(ctx), center_first=False, cal_step_mm=1.0)
    try:
        cell["robot"].api.MoveLin(*ROBOT_INIT_VARS["align_pose"])
        time.sleep(0.2)
        first = cell["vision"].wait_for_result(timeout=5)["data"]
        assert first["found"] and not first["clipped"]
        with caplog.at_level(logging.INFO, logger="test.lens.vision"):
            cal = lens_cell.run_calibration(cell, ctx, cfg)
    finally:
        _stop_cell(cell)
    retries = [r.getMessage() for r in caplog.records if "redoing the step smaller" in r.getMessage()]
    assert any("at +x" in m for m in retries), retries
    J = cal.model.J_at(0.0)
    assert np.allclose(J, bench.J, rtol=0.05, atol=15), J


def test_prod_sizes_the_starting_beam_and_keeps_that_pose(monkeypatch):
    """start_beam_diameter_um: the first lens's beam (474 um at align_pose) is
    brought to ~330 um by a z move (searched within align_pose +/- z_limit_mm)
    before calibrating; the z limits are then z_limit_mm around that sized
    pose. The next lens of the same run starts there (no resizing, same
    limits). The view gets z in align_pose terms."""
    from app_logic import lens_cell
    from app_logic.prod import prod_cycle
    cals, published, zs = [], [], []
    real = lens_cell.calibrate

    def spy(*a, **k):
        cal = real(*a, **k)
        cals.append((cal.lens.origin.copy(), tuple(cal.z_limits_mm)))
        return cal

    monkeypatch.setattr(lens_cell, "calibrate", spy)
    bench = Bench()
    cell = _make_cell(bench=bench)
    api = cell["robot"].api
    real_rel = api.MoveLinRelTrf

    def rel(*a):
        real_rel(*a)
        zs.append(float(bench.lens[2]))

    api.MoveLinRelTrf = rel
    target = 330.0
    try:
        ctx = FakeContext({**FAST, "start_beam_diameter_um": target, "start_beam_tolerance_um": 20})
        for _ in range(2):
            prod_cycle(cell, ctx)
            published.append(ctx.published["lens_calibration"])
    finally:
        _stop_cell(cell)
    (o1, lim1), (o2, lim2) = cals
    z_goal = -3.0 + np.sqrt(target ** 2 - 150.0 ** 2) / 150.0         # bench: -1.04 mm
    assert abs(o1[2] - z_goal) < 20 / 150.0 * 1.5, o1                   # within ~tolerance
    assert lim1 == pytest.approx((-3.0, 3.0)) and lim2 == pytest.approx((-3.0, 3.0))
    assert np.linalg.norm(o2) < 1e-9, o2                                # next lens: already there
    for p in published:                                                 # view: from align_pose
        assert p["z_limits_mm"] == pytest.approx([o1[2] - 3.0, o1[2] + 3.0], abs=1e-3)
    assert min(zs) >= o1[2] - 3.0 - 1e-6 and max(zs) <= o1[2] + 3.0 + 1e-6, (min(zs), max(zs))


def test_an_unreachable_starting_size_is_a_fault():
    """2000 um can't be reached (910 um at z +3): calibration stops with
    StartSizeError (the task faults) after the sizing moves, the lens left at
    the best z, which is inside align_pose +/- z_limit_mm; no calibration
    move follows."""
    from app_logic import lens_cell
    from app_logic.beam_alignment import StartSizeError
    bench = Bench()
    cell = _make_cell(bench=bench)
    ctx = FakeContext({**FAST, "start_beam_diameter_um": 2000.0}, {"held_lens": 1})
    try:
        cell["robot"].api.MoveLin(*ROBOT_INIT_VARS["align_pose"])
        with pytest.raises(StartSizeError, match="2000 \\+/- 30 um not reached.*beyond z_limits_mm"):
            lens_cell.run_calibration(cell, ctx)
        moves = [m for m in cell["robot"].api.moves if m[0] == "rel"]
    finally:
        _stop_cell(cell)
    assert bench.lens[2] == pytest.approx(3.0, abs=1e-6)              # best z, at the limit
    assert all(abs(m[1][0]) < 1e-9 and abs(m[1][1]) < 1e-9 for m in moves), moves   # z only
    assert len(moves) <= 2, moves                                       # probe + one more
    assert "lens_calibration" not in ctx.published


def test_prod_returns_and_skips_a_slot_without_a_lens(monkeypatch):
    """Slot 1 holds no lens: the raw laser (1600 um, over no_lens_diameter_um)
    reaches the camera. PROD sends no calibration move, puts the "lens" back
    (gripper opened), skips slot 1 for the rest of the run and goes on; the
    next time round it goes from slot 3 to slot 2. A new run tries slot 1 again."""
    from app_logic import lens_cell
    from app_logic.prod import prod_cycle

    class NoLensBench(Bench):
        empty = False

        def frame(self):
            self.d0, self.k = (1600.0, 0.0) if self.empty else (D0_UM, K_UM_PER_MM)
            return super().frame()

    bench = NoLensBench()
    picked = []
    real_pick = lens_cell.pick

    def pick(devices, context, slot):
        picked.append(slot)
        bench.empty = slot == 1
        return real_pick(devices, context, slot)

    monkeypatch.setattr(lens_cell, "pick", pick)
    cell = _make_cell(bench=bench)
    ctx = FakeContext({**FAST, "n_slots": 3, "n_targets": 1})
    try:
        prod_cycle(cell, ctx)
        rel_after_first = [m for m in cell["robot"].api.moves if m[0] == "rel"]
        releases_after_first = cell["gripper"].calls.count("release")
        assert ctx.variables["held_lens"] == 0 and ctx.variables["next_slot"] == 2
        assert ctx.variables["lenses_aligned"] == 0
        for _ in range(3):
            prod_cycle(cell, ctx)
        assert lens_cell.next_unskipped_slot(FakeContext({"n_slots": 3})) == 1   # new run
    finally:
        _stop_cell(cell)
    assert rel_after_first == []                     # no calibration move without a lens
    assert releases_after_first >= 1                 # the "lens" was put back
    assert picked == [1, 2, 3, 2], picked
    assert ctx.variables["lenses_aligned"] == 3
    assert ctx.variables["next_slot"] == 3


def test_every_slot_empty_is_a_fault():
    from app_logic import lens_cell
    ctx = FakeContext({"n_slots": 2})
    lens_cell.skip_slot(ctx, 1)
    lens_cell.skip_slot(ctx, 2)
    with pytest.raises(lens_cell.CellError, match="no lens found in any of the 2 slots"):
        lens_cell.next_unskipped_slot(ctx)
