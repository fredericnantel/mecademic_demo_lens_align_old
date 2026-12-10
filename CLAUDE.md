# Laser lens alignment demo: context for Claude Code

Handoff from a long claude.ai chat where `beam_analysis.py` and
`beam_alignment.py` were developed. Read this before changing either file.

## The setup

- **Demo**: a Mecademic robot holds a lens in a laser beam; a camera behind
  the lens sees the beam spot. The robot moves the lens so the spot matches
  target circles shown on screen, in position (x, y) and size (z). Lenses are
  swapped between alignment runs, and calibration is redone for each lens.
- **Lens axes** (robot): x, y move the lens across the beam (the spot moves
  on the camera); z moves it toward / away from the camera (spot size
  changes through focus). Moves are relative, in the tool reference frame
  (`MoveLinRelTrf`, the default in `MecademicLensRobot`; `frame="wrf"` for
  world).
- **Camera**: Teledyne DALSA Genie Nano-C2450 (GigE), 2464 x 2056, 3.45 um
  pixels, `BayerRG8` (the device delivers 8-bit RGB frames). Acquired with
  `harvesters`. The whole pipeline runs at about **8-9 fps** (fine), with a
  camera + processing delay of around half a second or more after a move.
- **Beam**: hard-edged (flat-top / apertured) disc, often with strongly
  uneven brightness inside (one side much brighter, sometimes a sharp
  internal bright/dim step), elliptical when the lens is tilted, dim and
  large when defocused. Background has fixed-pattern banding and hot pixels.
- **App infrastructure** (`mecademic_demo_app`): a `cv_process` device calls
  `analyze(frame, params) -> AnalysisResult(image, data, ok)` on its own thread
  (`from devices.CVProcessDevice import AnalysisResult`), with `params` =
  `analysis_params` from `config.yaml`. Task code reads
  `vision.last_result()["data"]`. The demo now lives in **`app_logic/`** (a
  package): the device loads `app_logic.beam_analysis`, and task code doing
  `from . import beam_analysis` gets the SAME module object, so
  `enable_targets()` / `next_target()` / `reset_targets()` DO work from task
  code (`lens_cell.py` uses them). This is only true when both resolve to the
  same module name: in a flat workspace use the `try: from . import ... /
  except ImportError: import ...` idiom the task files use. After toggling,
  wait a couple of results (`lens_cell.wait_frames`) before reading the data.
  `beam_alignment.py` itself still reads only the data dict.

## Files

All in `app_logic/` (the repo's default workspace):

| File | Role |
|---|---|
| `beam_analysis.py` | The device's analysis: finds the beam, fits its edge, generates target circles, draws the display. |
| `beam_alignment.py` | `calibrate()` then `align()`, reading only the data dict and driving the robot. `should_abort` / `should_stop` hooks (see below). |
| `lens_cell.py` | Shared helpers: params, robot-variable poses (`load_robot_vars`: `StartProgram("init")` + `WaitIdle`, then `robot.api.variables.<name>` for `trf`, `slot1_pose` (gripper DOWN on slot 1), `slot1_pose_up` (above slot 1), `slot_pitch` (a POSE offset per slot, any direction), `slot_sideways_dist` (optional POSE offset: `pick` comes down at slot - offset and slides onto the lens before closing; `place` opens at the slot and slides back by -offset before going up; unset / zero = straight down/up), `align_pose`, `park_pose` (unset = above slot 1), `shipment` (SHIPMENT position in JOINT angles; optional for the other tasks, SHIPMENT faults if unset); run by every `setup_motion`), `pick` (opens the gripper first only if it is not already open: `gripper.api.position()` within 2 % of `open_position`) / `place` (keep `held_lens`), `park`, `go_to_beam`, `run_calibration`, `run_alignment` (targets off -> calibrate -> targets on -> align -> targets off). Every robot move checks `context.abort_requested()`. |
| `prod.py` | One lens per cycle: Pick lens -> Move to beam -> Calibrate -> Align -> Return lens; `next_slot` advances 1..`n_slots`. Refuses to start while `held_lens != 0`. `stopped_because` "beam lost" / "target timed out" only warn (lens still returned). If a calibration recentred the beam, later cycles of the SAME run go to that centred pose instead of `align_pose` (`go_to_beam(use_centred=True)`, `lens_cell._centred_start`, keyed on the running task; other tasks and new runs use `align_pose`). **No lens**: a start-of-calibration beam over `no_lens_diameter_um` (1250 um; raw laser) raises `lens_cell.NoLensError` before any calibration move; PROD warns, still runs Return lens, skips that slot for the rest of the run (`lens_cell.skip_slot` / `next_unskipped_slot`, keyed on the running task like `_centred_start`; all slots skipped = fault) and doesn't count it in `lenses_aligned`. Other tasks fault. |
| `home.py` | Hide targets, set TRF/speeds, park (straight up to park z first if lower). Does NOT return a held lens; warns. |
| `calib.py` | CALIBRATION: calibrate the held lens only; logs reachable diameters. |
| `shipment.py` | Park (straight up if lower, then `park_pose`), then `MoveJoints` to the robot variable `shipment` (joint angles; `lens_cell.go_to_shipment`); open the gripper only if no lens is held. |
| `manual_actions.py` | Inspect once, Pick up (`next_slot`), Drop off (`held_lens`), Align once (lens stays held), Skip / Reset / Show / Hide targets. |
| `custom_view/` | /view/ page: processed feed + **Lens mount** (slots, held / next lens; from `/api/context`) + **Lens position** (x/y across the beam with a 12 s trail, z vs beam diameter on the lens's focus curve with limits / focus / target size). `__init__.py`: source `lens_pose` (cached `GetRtTargetCartPos`, 15 Hz) -> `lens_location()` = offset from `align_pose` in its own (tool) frame + where ("beam" / "slot" / "moving"). Task code publishes `cell_geometry` (`lens_cell.publish_geometry`, in `setup_motion`: exists once a task ran after INITIALIZE) and `lens_calibration` (after `calibrate`; its `beam_centre_mm` = [[x, y, z], ...] lens offsets from `align_pose` that put the beam on the active area's centre, from the lens model, drawn as the x/y panel's red dot at the lens's z, which is always the panel's centre (lens and trail drawn relative to it); `Lens.origin` = the centring move, since calibration's p = 0 is the centred pose). `cell.js` draws plain SVG. |
| `config.yaml`, `context.yaml` | Devices + manual actions + sequences; speeds (`cart_lin_vel` / `cart_acc` = transfers: pick, place, to the beam, park, set by `setup_motion`; `beam_lin_vel` / `beam_acc` = in front of the camera: set by `run_calibration` via `lens_cell.set_speed(..., "beam")`, kept through align and the logo), `n_slots`, gripper waits, alignment settings; variables `held_lens` (0 = none), `next_slot`, `lenses_aligned`, `targets_completed`. |

`tests/test_lens_demo.py` runs the workspace against a simulated bench (rendered
beam disc through the real `beam_analysis.analyze`, fake robot/gripper):
1 move per target, abort sends no further move, stop still returns the lens.
The old simulated template is `examples/simulated_cell/` (tests use it);
`examples/gige_cv_analysis/` is back to the plain blob-analysis example.

**Logo after alignment** (`draw_logo`, default on): after `align()`, the beam
draws the Mecademic M (`lens_cell.draw_logo`, step "Draw logo"). The M is
planned in camera um (`logo_waypoints_um`, centred in the active area,
`logo_width_frac` of its width, upright for `flip_y`) and turned into lens
moves with that lens's calibration (`model.xy_for`), at a z giving
`logo_spot_um` (0 = the logo's stroke, 0.146 x width; M path = centre line of the logo SVG) (draw_logo measures the spot at the start of the M and corrects z until within 3 %;
logs "planned / measured" and the line / width ratio; a spot the lens can't reach enlarges the M) on the focus curve; strokes are slowed with
`SetCartLinVel` to last `logo_stroke_s`. beam_analysis `start_trace()` makes
the enhanced display a long exposure (per-pixel max of display levels above
only pixels inside THAT frame's own edge ellipse (exact sub-pixel test), shown at
>= `trace_min` (0.3) of the colour scale so the beam's dim side isn't drawn in the
background's dark blue (both made the line look ~13 % thinner than the spot);
overlays hidden), then
`freeze_trace()` holds the image (data keep updating, `data["trace"]`) until
`run_calibration()` calls `clear_trace()` (or the "Clear logo" action). A
failed logo only warns (the lens is still returned); skipped on STOP.

**Editable analysis params**: `cv_process` devices take `editable_params:`
(names, or name -> {min, max, choices, unit, group, description, type}) and
`params_file:`; they then get the Features dialog (Settings > Devices >
vision > Features...). Apply = from the next frame (the params dict is
swapped whole, never mutated); Save writes `app_logic/analysis_params.yaml`,
applied over `analysis_params` at every INITIALIZE, so a value there WINS over
config.yaml (delete the file to go back). Refused while a task runs. Code in
`devices/CVProcessDevice.py` (end of class), tests `tests/test_cv_params.py`.

**Stop / abort**: `context.stop_requested()` / `context.abort_requested()` were
added to `core/AppContext.py` (bound per task in `core/Task.py`). `align()`
ends between moves on stop (`stopped_because="stop requested"`); on abort,
`AlignAborted` is raised before any further move (ABORT's `ClearMotion` alone
doesn't stop code waiting on the camera from sending the next move).

## beam_analysis.py

Needs `opencv-python-headless` (add to requirements.txt). ~20 ms per call
without display, ~40 ms with. Module-level state (profiler caches, display
averager, dark frame, targets) is kept between calls, rebuilt when params
change, and guarded by a lock. Do NOT use `from __future__ import
annotations` together with `@dataclass` (breaks loading the module by file
path, which the device may do).

**Pipeline per frame**
1. `channel` ("max" default; "red" for a red laser) + active-area crop
   (`area_width/height`, `area_center_x/y`) to exclude lens-clipped edges.
   Software crop only (see hardware ROI below).
2. Background: tilted plane fitted to the area border (or a dark frame:
   `dark_frame` param or `set_dark()`); noise sigma floored at 1 count for
   8-bit data.
3. Detection: downsampled search, **integrated SNR** over the brightest blob
   vs `detect_snr` (default 20), so dim large beams are found. Pure noise
   scores ~7.
4. Seed: power-weighted moments in a capped, block-binned region (binning
   auto from beam size; fixes dim defocused beams).
5. **Edge fit** (the only size/position method the user wants; D4sigma, D86,
   FWHM etc. were removed on request): 120 rays from the seed centre; on each,
   find where the profile falls to THAT RAY's background (its outer part)
   + max(`edge_k` x noise, `edge_end_frac` (0.2) x the beam's level on that
   ray) and stays there, then take the steepest drop just inside that point (so an internal
   bright/dim step is never taken as the edge); sub-pixel; robust ellipse fit
   (`fitEllipseDirect`, falls back to `fitEllipse`, NaN-guarded). Sub-pixel
   edge = centroid of the gradient's upper half over +/- 2 px (not a 3-point
   parabola: ~15-25 % less jitter).
6. Uniformity: linear tilt and residual non-uniformity inside 80 % of the
   edge ellipse; offset between power centroid and edge centre.
7. Motion-aware averaging (`smooth_frames`, default 5): reported centre /
   size / angle averaged over the last frames while the beam is still,
   restarted when it moves (> `smooth_reset_k` x window jitter and >=
   `smooth_reset_um`, 2x for D). Per-frame values in `raw_x_um`, `raw_y_um`,
   `raw_diameter_um` (+ `_px`); `ResultReader.single` uses those, so
   alignment timing / settling is unchanged. Rig (Nov 27, D 318 um, still):
   per-frame sd x 0.8-0.9, y 0.7, D 2.2-2.9 um; `tools/beam_jitter.py`
   measures it live.

**Data dict** (JSON-serialisable): `found`, `status` ("ok" / "no beam" /
"edge not found"), `x_px, y_px` (edge centre, FULL-FRAME camera pixels even
with a crop), `major_px, minor_px, diameter_px` (= sqrt(major x minor)),
`angle_deg`, `ellipticity`, centroid / tilt / non-uniformity fields, `_um`
versions, `saturated`, `clipped` (edge ellipse runs off the active area),
`detect_snr`, `area_px`, `time_ms`, `frame` (counter, used by the alignment
script to know a result is fresh), and `target` (below). `ok` = found and not
clipped.

**Targets** (`targets_enabled`, default false): one circle at a time, random
position inside the active area and random radius
(`target_min/max_radius_um`), completed when the beam centre is within
`target_tolerance_um` AND (with `target_match_size`) the diameter within
`target_size_tolerance_um`, for `target_hold_frames` frames. `data["target"]`:
`enabled`, `index`, `completed` (counter: use it, not the one-frame `reached`
flag), `done`, target `x/y/diameter` (`_px`, `_um`), `dx/dy` (target - beam:
how far the BEAM must move), `distance`, `size_error` (+ = beam must grow),
`position_ok`, `size_ok`, `inside`, `hold`, `last_completed`, tolerances.
Also `target_count`, `target_list`, `target_seed`. Module functions
`enable_targets()`, `next_target()`, `reset_targets()`,
`set_target_size_range()` exist but the task code can't reach them.

**Display**: `display` "enhanced" (denoised false colour: float area-average,
row/column banding removal, hot-pixel median, motion-aware temporal averaging
with no trail, black level just above noise, white at the beam's own peak),
"raw", or "none". `display_width` (default 800) is exact. `show_text`
(default **false**): text overlays off, shapes kept (orange edge ellipse +
centre cross, white centroid cross, target circle + arrow; the major-axis
line was removed on request). `axes` (default true): scales on left and
bottom in margins, measured from the **displayed area's corner** (not the
sensor), `axis_unit` mm/um/px. `flip_y` (default **true**): image shown
vertically flipped to match the physical camera, y scale increasing upward.
Display only: data keep camera rows, whose numbers already increase
physically upward, so data y / dy increase upward on screen.

## beam_alignment.py

```python
from beam_alignment import AlignConfig, MecademicLensRobot, align, calibrate
get_data = lambda: vision.last_result()["data"]
lens_robot = MecademicLensRobot(robot)          # TRF by default
cfg = AlignConfig(z_limits_mm=(-1.0, 1.0), n_targets=5)
cal = calibrate(get_data, lens_robot, cfg)      # targets may be off
# ... targets_enabled on ...
summary = align(get_data, lens_robot, cal, cfg) # needs targets on
```
`align(get_data, robot, cfg)` (old form) calibrates first. The same
`Calibration` can be reused for several `align()` calls. **Nothing else may
move the lens between `calibrate()` and `align()`**: lens position is tracked
from where calibration started (z limits are relative to it).

**calibrate()**
0. Centring (`center_first`, default on): if the beam is clipped or more than
   `center_tolerance` (0.1) of the active area's smaller side from its centre,
   two probe moves of `cal_step_mm` (x, y; reversed if the beam is lost) give
   a rough x/y map, then up to `center_max_moves` x/y moves (Broyden-updated
   map, capped by `max_step_mm` and `center_max_mm` from the start) bring it
   to the centre. z untouched. Assumes `center_delay_s` (1 s) of camera delay
   (not measured yet). Lens positions (z limits too) are relative to the
   CENTRED pose, and the lens ends there, not where it started. Fails only if
   no beam is found at all; an unusable map only warns.
0b. Starting size (`start_d_um`, workspace param `start_beam_diameter_um`, 0 = off;
   `start_beam_tolerance_um`): if the beam diameter is off, a z probe move
   (`start_z_probe_mm`) then secant z moves (<= `start_max_moves`) bring it within
   tolerance, searching inside `z_limits_mm` (align_pose-based); ends at the best z
   measured. Lens positions then start there (`Lens.origin` += the move). REACHED
   (also "no change needed"): z limits = `sized_z_limits_mm` (workspace: +/-
   `z_limit_mm`) around the sized pose (user's choice: targets are sized for a
   range around the starting size; worst case 2 x z_limit_mm from align_pose).
   NOT reached (unreachable, no steady beam, beam lost / clipped, diameter not
   changing with z): `StartSizeError` -> the task FAULTS, lens left at the best z
   (inside the align_pose-based limits), still in the gripper. Then centring runs
   again.
   `lens_cell.run_calibration` also shifts z limits when the start pose isn't at
   align_pose z, so `z_limit_mm` is always about align_pose; `run_alignment` passes
   the calibration's limits to `align()`; `lens_calibration` z values are published
   from align_pose. PROD reuses the sized pose like the centred one.
1. Delay measurement: one test move of `cal_step_mm` in x; time from the
   robot reporting done until results show the beam settled = camera +
   processing delay (printed with the fps).
2. x/y map at the start z (5 settled points, +/- `cal_step_mm`), then the
   beam sent to the 4 corners of +/- `cal_span` (0.3) of the active area
   (the x/y response isn't perfectly linear: measure it at the scale of real
   moves), unless a valid saved file. A +/- step that loses or clips the beam is
   redone `cal_retry_shrink` (0.5) x smaller, up to `cal_retries` (3) times, before
   `BeamClipped`; a z-end map (step 4) whose start is clipped is redone nearer z = 0
   the same way, then skipped with a WARNING.
3. z scan over the WHOLE `z_limits_mm` range (`z_scan_mm` None / workspace
   param 0; `z_steps` 11): focus curve and the z-coupled sideways shift.
4. x/y maps at 0.8 x both ends of the z range (how sensitivity changes
   with z, measured where alignment goes instead of extrapolated).
5. Saved file check: if `lens_calibration.json` (path printed in full; CWD-
   relative by default) predicts the test move worse than `recheck_tolerance`
   (5 %), it's discarded and x/y recalibrated.

**Models**
- `LensModel`: beam position f(p) = (J + z*B) @ (x, y) + a*z + a2*z^2 in absolute lens
  coordinates (a z move with the lens off-axis also shifts the beam by
  z*B@(x,y); a per-move model got this wrong). Fitted by ridge regression on
  the CHANGE between consecutive settled measurements (`Chain`), so slow
  drift of where the beam lands can't corrupt it; recent pairs weighted more
  (`learn_memory`). Refined after every move; saved as J at focus + B.
- `FocusModel`: fitted ROBUSTLY (best 3-point curve by median relative
  residual, then weighted refit on agreeing points; saturated points only if
  < 5 others; `outliers` logged with a WARNING; the z scan logs every point
  "z scan (mm:um)"). Nov 30 rig: ~60 % of calibrations had fitted 22-30 um/mm
  and focus 18-32 mm away while every lens really changed 45-46 um/mm (from
  the alignment moves) - a few wrong near-focus diameters bent the plain fit,
  giving a bogus "smallest reachable spot" of 320-550 um (thick logo). The
  logo now also recomputes the reachable range from the focus curve after
  alignment. D(z)^2 = D0^2 + k^2 (z - zf)^2 for focus / range /
  extrapolation, but z for a diameter is interpolated from measured (z, D)
  points on the working side of focus (hard-edged beams don't follow the
  formula). Never crosses focus (`focus_side`).

**align() loop**: moves computed from SETTLED, averaged measurements; one
combined x/y/z move per step (gain 1); x/y solved at the new z; z from the
focus curve anchored at the measured diameter; once a move is needed, both
position and size are corrected if off by more than `aim_fraction` (0.25) of
their tolerance (aim for the middle; leaving one near its tolerance edge was
the main late-alignment cause of second moves); clipped beam -> x/y only
(diameter unreliable); per-move log "beam shift X of Y um predicted (+/-%)"
and `summary.moves` to spot systematic error. Stops on: targets disabled,
sequence done, `n_targets`, beam not found for `beam_timeout_s`, target
timeout (can't skip: no access to `next_target()`), Ctrl+C.

**Settling** (`ResultReader.settle`): ignores results arriving within
1.25 x measured delay + `settle_time_s` of the move ending; then needs
`stable_frames` consecutive frames with little scatter about a linear trend
(`stable_um`) AND trend speed below `max_drift_um_s` (a still-moving lens is
not "settled"; slow drift is OK); for sizeable moves also rejects stale frames
still showing the old position / size.

**Safety**: z clamped to `z_limits_mm` on every move; `max_step_mm`,
`max_dz_mm` caps. User must confirm the lens can't reach the camera within
the z limits.

## History / lessons (why things are the way they are)

- Nov 27 rig captures (Save frames action -> app_logic/captures/*.npz):
  diameter jitter of 23 um sd on a ~270 um beam and 17 um on saturated spots
  came from the ray end point: with 8-bit data the smoothed noise is tiny, so
  a background 1 count higher on one side (or a glow around a saturated core)
  kept rays "above background" far outside the beam. Per-ray background +
  `edge_end_frac` fixed it: 0.04-0.24 um sd per frame on all 6 captures, edge
  at the 50 % intensity crossing (diameters read up to ~10 % smaller than
  before for those beams). Regression frames: tests/data/rig_beam_frames.npz.

- Rig logs (Nov 2026, 122 lenses, 2732 targets): 4.4 % of targets needed 2+
  moves, ~13 % of a fresh lens's first 5 vs ~2 % later, growing with move size
  and z reached: calibration probed only +/-1 mm in x/y and z while alignment
  uses +/-5 mm of z and ~2-3 mm x/y moves. Hence the full-range z scan, maps
  at both z ends, the `cal_span` corners, and `aim_fraction`. Rig-like
  bench (`RigBench` in tests): 4/90 -> 0/90. Measure on the rig with
  `python3 tools/alignment_stats.py --since "<time>"`.

- Fixed-frame settling broke at the real ~8-9 fps: mid-move frames were read
  as settled -> consistent undershoot, a second move, and a learned (and
  saved) calibration that got worse. Fixed by measured delay + time-based
  wait + speed limit. A 1 s-delay simulation went from 2-16 moves/target to 1.
- Detrended steadiness was added for laser drift, but allowed a moving lens
  to pass; hence the speed limit.
- An absolute-position model fitted to absolute points was corrupted by beam
  drift; hence learning from consecutive pairs.
- Steepest-gradient edge picked internal bright/dim steps; hence the
  "where does the beam end" logic.
- Old peak-based detection missed dim defocused beams; hence integrated SNR.
- Auto-contrast on the 99.9th percentile washed out tiny focused spots;
  contrast now uses the beam's own peak.

## Open items

1. **Calibration file with lens swaps**: the workspace uses
   `lateral_cal_file=None` (always measure the held lens; `lens_cell.align_config`).
   A per-lens file (`f"lens_calibration_{slot}.json"`) would save ~10 moves per
   cycle if that time matters.
2. **Hardware ROI**: the camera stops streaming and then stops responding on
   ANY ROI change through harvesters (even height-only, even with a fresh
   acquirer). Unresolved; suspected GenTL producer or firmware. Suggested:
   test in Sapera CamExpert; try another producer. Software crop works and is
   what's used.
3. **Bayer data**: frames are colour-sensor data; a single-colour laser lights
   only some pixels. `channel` handles the RGB the device delivers; worth
   checking tightly focused spots on real hardware.
4. **Validation**: everything was tested on simulators (stale frames, ringing,
   z-dependent sensitivity, non-ideal focus curve, rotated / mirrored axes,
   8.5 fps, smooth robot motion, drift), not yet confirmed on the real rig.
   The mecademicpy calls (`MoveLinRelTrf` / `MoveLinRelWrf`, `WaitIdle`)
   should be checked against the installed version.

## Working with this user

- Wants complete working files, tested; explain what changed and why,
  briefly, with numbers from tests.
- Priority for alignment: hit each target in ONE move.
- Display preferences: text off by default, scales on, y flipped, no
  orientation line on the beam.
- Example `analysis_params`:

```yaml
analysis_params:
  channel: red
  pixel_size_um: 3.45
  area_width: 0.6
  area_height: 0.6
  detect_snr: 20
  edge_k: 5
  display: enhanced
  show_text: false
  axes: true
  flip_y: true
  targets_enabled: false        # turned on for alignment
  target_min_radius_um: 250     # keep inside the reachable range align() prints
  target_max_radius_um: 800
  target_tolerance_um: 50
  target_size_tolerance_um: 30
  target_hold_frames: 5
```
