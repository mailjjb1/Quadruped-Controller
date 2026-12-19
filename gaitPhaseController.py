"""Build changed-joint phases from the existing manual/clickable control windows.

IkDragWindow owns all UI state and the click-to-position calculations.
This controller reads its requested angles and packages only changed joints
into a GaitPhase. No motors or UI widgets are modified here.
"""

import math

from gaitPhase import GaitPhase
from ikDragWindow import IkDragWindow
from jointId import JointId
from limbId import LimbId


class GaitPhaseController:
    def __init__(self, windows: list[IkDragWindow]) -> None:
        if not windows:
            raise ValueError("No IK windows configured")
        if len(windows) > 4:
            raise ValueError("Maximum of four windows supported")

        self._windows = list(windows)
        self._previousTargets: dict[LimbId, dict[JointId, float]] = {}
        self._durationS: float | None = None

        for window in self._windows:
            limbId = window.getLimbId()
            if limbId in self._previousTargets:
                raise ValueError(f"Duplicate limb: {limbId}")

            durationS = window.getDurationS()
            if not math.isfinite(durationS) or durationS <= 0:
                raise ValueError("Invalid phase duration")
            if self._durationS is None:
                self._durationS = durationS
            elif not math.isclose(self._durationS, durationS):
                raise ValueError("Window durations do not match")

            # A snapshot of the measured startup positions prevents any
            # motor command before the user moves a slider or clicks.
            self._previousTargets[limbId] = window.getJointTargets()

    def generateIkPhase(self) -> GaitPhase | None:
        """Return one phase containing changed joints, or None if unchanged.

        The UI already selects joint targets (including click-to-position).
        This method does not re-run IK or alter the windows' values.
        """
        changedTargets: dict[LimbId, dict[JointId, float]] = {}
        currentTargets: dict[LimbId, dict[JointId, float]] = {}

        for window in self._windows:
            limbId = window.getLimbId()
            current = window.getJointTargets()
            previous = self._previousTargets[limbId]

            changed = {
                jointId: angle
                for jointId, angle in current.items()
                if angle != previous[jointId]
            }
            if changed:
                changedTargets[limbId] = changed
                currentTargets[limbId] = current

        if not changedTargets:
            return None

        # As with the old main.py logic, record a snapshot when the phase
        # is produced. main.py only calls us when ready to dispatch/preview.
        self._previousTargets.update(currentTargets)
        assert self._durationS is not None
        return GaitPhase(targets=changedTargets, durationS=self._durationS)
