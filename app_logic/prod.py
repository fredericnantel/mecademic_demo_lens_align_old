"""PROD task: one lens per cycle.

Pick the lens from ``next_slot`` -> into the beam -> calibrate (how the beam
moves with the lens, focus curve) -> align it onto ``n_targets`` target
circles -> put it back -> ``next_slot`` advances (1 -> n_slots -> 1).

If a calibration had to recentre the beam, the rest of the run's lenses go to
that centred pose instead of align_pose (no recentring each cycle); a new PROD
run starts from align_pose again.

If the beam at the start of calibration is larger than no_lens_diameter_um
(raw laser: no lens in the gripper / slot empty), the cycle puts the "lens"
back anyway (in case one is held), skips that slot for the rest of the run and
goes on with the next one. A new PROD run tries every slot again.

STOP ends the alignment between two moves, then the cycle still puts the lens
back. ABORT stops at once and leaves the lens in the gripper (held_lens):
HOME parks, "Drop off" puts it back.
"""

from typing import Dict

from core import AppContext
from devices import Device

try:
    from . import lens_cell as cell
except ImportError:  # pragma: no cover - depends on how the workspace is loaded
    import lens_cell as cell

#: Alignment endings that are worth a warning but not a fault: the lens is
#: still put back and the next cycle runs.
SOFT_ENDINGS = ("beam lost", "target timed out")


def prod_cycle(devices: Dict[str, Device], context: AppContext):
    held = cell.held_lens(context)
    if held:
        raise cell.CellError(f"a lens (slot {held}) is in the gripper: put it back with "
                             f"'Drop off' before starting PROD")
    slot = cell.next_unskipped_slot(context)     # past slots found empty in this run
    vision = devices[cell.VISION]

    with context.step("Pick lens"):
        cell.pick(devices, context, slot)
    with context.step("Move to beam"):
        # align_pose, or where an earlier cycle's calibration centred the beam
        cell.go_to_beam(devices, context, use_centred=True)

    # opens the "Calibrate" and "Align" steps
    try:
        summary = cell.run_alignment(devices, context)
    except cell.NoLensError as e:
        vision.logger.warning(f"{e}: returning it and skipping slot {slot} for the rest "
                              f"of this run.")
        summary = None
        cell.skip_slot(context, slot)
    if summary is not None and summary.stopped_because in SOFT_ENDINGS:
        vision.logger.warning(f"Lens {slot}: alignment ended early ({summary.stopped_because}).")

    with context.step("Return lens"):
        cell.place(devices, context, slot)
    if summary is not None:
        context.set_variable("lenses_aligned", int(context.get_variable("lenses_aligned", 0)) + 1)
    cell.advance_slot(context)
