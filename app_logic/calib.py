"""CALIBRATION task: calibrate the lens in the gripper, without aligning.

Logs the camera/processing delay, the x/y map (how the beam moves per mm of
lens) and the focus curve, and the beam diameters reachable within
z_limit_mm: keep target_min/max_radius_um (config.yaml, analysis_params)
inside that range. PROD recalibrates every lens anyway; this is for setting
up a new lens type. The lens ends with the beam centred in the active area.
"""

from typing import Dict

from core import AppContext
from devices import Device

try:
    from . import lens_cell as cell
except ImportError:  # pragma: no cover - depends on how the workspace is loaded
    import lens_cell as cell


def calib(devices: Dict[str, Device], context: AppContext | None = None):
    with cell.step(context, "Move to beam"):
        cell.go_to_beam(devices, context)
    with cell.step(context, "Calibrate"):
        cal = cell.run_calibration(devices, context)
    if cal.reachable_d_um is not None:
        lo, hi = cal.reachable_d_um
        devices[cell.VISION].logger.info(
            f"Calibration: reachable beam diameters {lo:.0f}-{hi:.0f} um "
            f"(target radii {lo / 2:.0f}-{hi / 2:.0f} um, minus the size tolerance).")
