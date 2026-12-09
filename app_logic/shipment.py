"""SHIPMENT task: park, then MoveJoints to the robot variable "shipment" (joint angles);
the gripper is opened only if no lens is held."""

from typing import Dict

from core import AppContext
from devices import Device

try:
    from . import lens_cell as cell
except ImportError:  # pragma: no cover - depends on how the workspace is loaded
    import lens_cell as cell


def shipment(devices: Dict[str, Device], context: AppContext | None = None):
    with cell.step(context, "Set up motion"):
        cell.setup_motion(devices, context)
    with cell.step(context, "Move to shipment pose"):
        cell.go_to_shipment(devices, context)
    if cell.held_lens(context):
        devices[cell.ROBOT].logger.warning("SHIPMENT: a lens is still in the gripper; "
                                           "gripper left closed. Use 'Drop off'.")
    else:
        with cell.step(context, "Open gripper"):
            devices[cell.GRIPPER].release()
