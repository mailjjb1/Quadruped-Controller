import math
import tkinter as tk
from tkinter import ttk

from jointId import JointId
from limbId import LimbId


class IkDragWindow:
    """Manual hip/knee/ankle controls with a clickable 2D leg preview.

    The old class name is retained so main.py does not need changing.
    The knee/ankle percentages refer to the motor's own configured
    servopos.position_min (0%) and servopos.position_max (100%).

    This window does not communicate with motors. A canvas click
    numerically selects the nearest reachable pose within the 0-100% slider
    limits; main.py still owns the GaitPhase and motor commands. The drawing
    is illustrative until joint zero/direction geometry is physically verified.
    """

    _CANVAS_SIZE = 300
    _CENTRE = 150
    _SCALE = 230  # pixels per metre
    _UPPER_LENGTH = 0.265
    _LOWER_LENGTH = 0.265
    _LEG_COLOUR = "#008C80"

    def __init__(
        self,
        parent: tk.Misc,
        limbId: LimbId,
        durationS: float,
        startingAngles: dict[JointId, float],
    ) -> None:
        if not isinstance(limbId, LimbId):
            raise TypeError("Invalid limb ID")
        if not math.isfinite(durationS) or durationS <= 0:
            raise ValueError("Invalid phase duration")

        self._limbId = limbId
        self._durationS = durationS
        self._targets: dict[JointId, float] = {}
        for jointId in (JointId.HIP, JointId.KNEE, JointId.ANKLE):
            angle = float(startingAngles[jointId])
            if not math.isfinite(angle) or not -90.0 <= angle <= 90.0:
                raise ValueError(f"{limbId.name}/{jointId.name}: invalid angle {angle}")
            self._targets[jointId] = angle

        self._window = tk.Toplevel(parent)
        self._window.title(f"Joint Control - {limbId.name}")
        self._window.resizable(False, False)

        frame = ttk.Frame(self._window, padding=15)
        frame.grid()
        controls = ttk.Frame(frame)
        controls.grid(row=0, column=0, sticky="n", padx=(0, 14))

        ttk.Label(
            controls,
            text="0% = motor minimum     100% = motor maximum",
        ).grid(row=0, column=0, sticky="w", pady=(0, 12))

        ttk.Label(controls, text="Knee position (%)").grid(
            row=1, column=0, sticky="w"
        )
        self._kneeSlider = tk.Scale(
            controls, from_=0.0, to=100.0, resolution=0.1,
            orient=tk.HORIZONTAL, length=295,
        )
        self._kneeSlider.set(self.angleToPercent(self._targets[JointId.KNEE]))
        self._kneeSlider.grid(row=2, column=0, sticky="w")

        ttk.Label(controls, text="Ankle position (%)").grid(
            row=3, column=0, sticky="w", pady=(8, 0)
        )
        self._ankleSlider = tk.Scale(
            controls, from_=0.0, to=100.0, resolution=0.1,
            orient=tk.HORIZONTAL, length=295,
        )
        self._ankleSlider.set(self.angleToPercent(self._targets[JointId.ANKLE]))
        self._ankleSlider.grid(row=4, column=0, sticky="w")

        ttk.Label(controls, text="Hip angle (degrees)").grid(
            row=5, column=0, sticky="w", pady=(8, 0)
        )
        self._hipSlider = tk.Scale(
            controls, from_=-90.0, to=90.0, resolution=0.5,
            orient=tk.HORIZONTAL, length=295,
        )
        self._hipSlider.set(self._targets[JointId.HIP])
        self._hipSlider.grid(row=6, column=0, sticky="w")

        ttk.Label(controls, text=f"Phase duration: {durationS:.2f} s").grid(
            row=7, column=0, sticky="w", pady=(12, 0)
        )
        self._status = tk.StringVar(value="Ready: no commands sent at startup")
        ttk.Label(controls, textvariable=self._status, wraplength=300).grid(
            row=8, column=0, sticky="w", pady=(8, 0)
        )

        graph = ttk.Frame(frame)
        graph.grid(row=0, column=1, sticky="n")
        ttk.Label(graph, text="Side view (+X forward)").grid(row=0, column=0)
        self._canvas = tk.Canvas(
            graph, width=self._CANVAS_SIZE, height=self._CANVAS_SIZE,
            bg="white", highlightthickness=1, highlightbackground="#cccccc",
        )
        self._canvas.grid(row=1, column=0)
        ttk.Label(
            graph, text="Click to position: green = pose; red X = request",
        ).grid(row=2, column=0, pady=(6, 0))
        ttk.Label(
            graph, text="Hip moves out of this 2D view",
            foreground="#666666",
        ).grid(row=3, column=0)
        self._buildCanvas()
        self._drawLeg()
        self._canvas.bind("<Button-1>", self._onCanvasClick)

        # Preview redraws immediately during dragging, but the requested motor
        # targets change ONLY after the user releases a slider or keyboard key.
        # This preserves the earlier release-to-command behaviour.
        self._kneeSlider.configure(command=self._drawPreview)
        self._ankleSlider.configure(command=self._drawPreview)
        for slider, callback in (
            (self._kneeSlider, self._onKneeChanged),
            (self._ankleSlider, self._onAnkleChanged),
            (self._hipSlider, self._onHipChanged),
        ):
            slider.bind("<ButtonRelease-1>", callback)
            slider.bind("<KeyRelease>", callback)

    @staticmethod
    def angleToPercent(angle: float) -> float:
        """Angle -> position percentage, matching the existing Joint mapping."""
        return (90.0 - angle) / 1.8

    @staticmethod
    def percentToAngle(percent: float) -> float:
        """0% motor minimum = +90deg; 100% motor maximum = -90deg."""
        if not math.isfinite(percent) or not 0.0 <= percent <= 100.0:
            raise ValueError("Joint percentage must be in [0, 100]")
        return 90.0 - percent * 1.8

    def getLimbId(self) -> LimbId:
        return self._limbId

    def getDurationS(self) -> float:
        return self._durationS

    def getJointTargets(self) -> dict[JointId, float]:
        """Return all requested angles; main.py sends only changed joints."""
        return dict(self._targets)

    def _onKneeChanged(self, _event=None) -> None:
        percent = float(self._kneeSlider.get())
        self._targets[JointId.KNEE] = self.percentToAngle(percent)
        self._hideClickTarget()
        self._drawLeg()
        self._status.set(f"Queued knee: {percent:.1f}%")

    def _onAnkleChanged(self, _event=None) -> None:
        percent = float(self._ankleSlider.get())
        self._targets[JointId.ANKLE] = self.percentToAngle(percent)
        self._hideClickTarget()
        self._drawLeg()
        self._status.set(f"Queued ankle: {percent:.1f}%")

    def _onHipChanged(self, _event=None) -> None:
        self.setHipTarget(float(self._hipSlider.get()))

    def setHipTarget(self, angle: float) -> None:
        """Queue a hip target from the PGP or the manual slider (degrees).

        This updates both the visible slider and the joint target read by GPC;
        setting a Tk Scale by itself would not update _targets.
        """
        if not isinstance(angle, (int, float)) or not math.isfinite(angle):
            raise ValueError("Hip angle must be a finite number")
        if not -90.0 <= angle <= 90.0:
            raise ValueError("Hip target must be between -90 and +90 degrees")

        self._hipSlider.set(angle)
        queuedAngle = float(self._hipSlider.get())
        self._targets[JointId.HIP] = queuedAngle
        self._status.set(f"Queued hip: {queuedAngle:.1f}°")

    def _drawPreview(self, _value=None) -> None:
        kneePercent = float(self._kneeSlider.get())
        anklePercent = float(self._ankleSlider.get())
        # Scale callbacks can arrive asynchronously after a canvas click
        # programmatically sets both sliders. Only clear the red click marker
        # when the user is actually previewing a different manual position.
        if (
            abs(kneePercent - self.angleToPercent(self._targets[JointId.KNEE])) > 0.051
            or abs(anklePercent - self.angleToPercent(self._targets[JointId.ANKLE])) > 0.051
        ):
            self._hideClickTarget()
        self._drawLeg(
            kneeDeg=self.percentToAngle(kneePercent),
            ankleDeg=self.percentToAngle(anklePercent),
        )

    @classmethod
    def findClosestPercentages(
        cls,
        x: float,
        y: float,
        currentKneePercent: float,
        currentAnklePercent: float,
        invertAnkle: bool = False,
        invertKnee: bool = False,
    ) -> tuple[float, float]:
        """Find the nearest foot position permitted by both 0-100% sliders.

        Uses a whole-range 1% search followed by a local 0.1% refinement.
        The same forward-kinematics convention used by the diagram is used
        here, including the FRONT_LEFT knee and ankle display inversions.
        This is numerical inverse positioning, *not* a physical calibration.
        """
        if not all(math.isfinite(v) for v in (x, y, currentKneePercent, currentAnklePercent)):
            raise ValueError("Invalid foot target or current joint percentage")
        if not (0 <= currentKneePercent <= 100 and 0 <= currentAnklePercent <= 100):
            raise ValueError("Current joint percentage outside [0, 100]")

        bestKnee = float(currentKneePercent)
        bestAnkle = float(currentAnklePercent)
        bestError = math.inf
        bestMotion = math.inf

        def check(kneePercent: float, anklePercent: float) -> None:
            nonlocal bestKnee, bestAnkle, bestError, bestMotion
            kneeDeg = cls.percentToAngle(kneePercent)
            ankleDeg = cls.percentToAngle(anklePercent)
            if invertKnee:
                kneeDeg = -kneeDeg
            if invertAnkle:
                ankleDeg = -ankleDeg
            _, _, (footX, footY) = cls.calculateLegPoints(kneeDeg, ankleDeg)
            error = (footX - x) ** 2 + (footY - y) ** 2
            motion = ((kneePercent - currentKneePercent) ** 2
                      + (anklePercent - currentAnklePercent) ** 2)

            # If two poses give practically the same foot position (within
            # 0.1 mm), prefer the one closer to the current slider settings.
            if error < bestError - 1e-8 or (
                abs(error - bestError) <= 1e-8 and motion < bestMotion
            ):
                bestKnee, bestAnkle = kneePercent, anklePercent
                bestError, bestMotion = error, motion

        # Preserve the existing pose when the user clicks on its current foot.
        check(bestKnee, bestAnkle)

        for knee in range(101):
            for ankle in range(101):
                check(float(knee), float(ankle))

        # Refine the coarse solution to match tk.Scale's 0.1% resolution.
        coarseKnee, coarseAnkle = bestKnee, bestAnkle
        startKnee = max(0, math.ceil((coarseKnee - 1.0) * 10))
        endKnee = min(1000, math.floor((coarseKnee + 1.0) * 10))
        startAnkle = max(0, math.ceil((coarseAnkle - 1.0) * 10))
        endAnkle = min(1000, math.floor((coarseAnkle + 1.0) * 10))
        for kneeTenth in range(startKnee, endKnee + 1):
            for ankleTenth in range(startAnkle, endAnkle + 1):
                check(kneeTenth / 10.0, ankleTenth / 10.0)

        return round(bestKnee, 1), round(bestAnkle, 1)

    def _onCanvasClick(self, event) -> None:
        """Convert a manual click to a foot target in metres."""
        x = (event.x - self._CENTRE) / self._SCALE
        y = (self._CENTRE - event.y) / self._SCALE
        self.setFootTarget(x, y)

    def setFootTarget(self, x: float, y: float) -> None:
        """Update the foot target using the existing click-to-position logic."""
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("Invalid foot target")

        px, py = self._toPixels(x, y)
        px = max(0, min(self._CANVAS_SIZE, px))
        py = max(0, min(self._CANVAS_SIZE, py))
        targetX = (px - self._CENTRE) / self._SCALE
        targetY = (self._CENTRE - py) / self._SCALE

        kneePercent, anklePercent = self.findClosestPercentages(
            targetX,
            targetY,
            currentKneePercent=float(self._kneeSlider.get()),
            currentAnklePercent=float(self._ankleSlider.get()),
            invertAnkle=(self._limbId == LimbId.FRONT_LEFT),
            invertKnee=(self._limbId == LimbId.FRONT_LEFT),
        )

        # Updating the sliders alone would NOT update _targets, which is what
        # main.py reads to construct a GaitPhase. Update both here as well.
        self._kneeSlider.set(kneePercent)
        self._ankleSlider.set(anklePercent)
        kneePercent = float(self._kneeSlider.get())
        anklePercent = float(self._ankleSlider.get())
        self._targets[JointId.KNEE] = self.percentToAngle(kneePercent)
        self._targets[JointId.ANKLE] = self.percentToAngle(anklePercent)
        # Never touch the HIP slider or its requested target.

        self._drawLeg()
        self._showClickTarget(px, py)
        displayedKnee = self._targets[JointId.KNEE]
        displayedAnkle = self._targets[JointId.ANKLE]
        if self._limbId == LimbId.FRONT_LEFT:
            displayedKnee = -displayedKnee
            displayedAnkle = -displayedAnkle
        _, _, foot = self.calculateLegPoints(displayedKnee, displayedAnkle)
        missCm = 100.0 * math.hypot(foot[0] - targetX, foot[1] - targetY)
        self._status.set(
            f"Click: knee={kneePercent:.1f}%, ankle={anklePercent:.1f}% queued; "
            f"estimated foot error={missCm:.1f} cm"
        )

    def _hideClickTarget(self) -> None:
        for line in self._targetCross:
            self._canvas.itemconfigure(line, state=tk.HIDDEN)

    def _showClickTarget(self, px: float, py: float) -> None:
        self._canvas.coords(self._targetCross[0], px - 6, py - 6, px + 6, py + 6)
        self._canvas.coords(self._targetCross[1], px - 6, py + 6, px + 6, py - 6)
        for line in self._targetCross:
            self._canvas.itemconfigure(line, state=tk.NORMAL)

    def _toPixels(self, x: float, y: float) -> tuple[float, float]:
        return (
            self._CENTRE + x * self._SCALE,
            self._CENTRE - y * self._SCALE,
        )

    @classmethod
    def calculateLegPoints(
        cls, kneeDeg: float, ankleDeg: float
    ) -> tuple[tuple[float, float], tuple[float, float], tuple[float, float]]:
        """Pure forward kinematics for drawing; no inverse kinematics."""
        knee = math.radians(kneeDeg)
        ankle = math.radians(ankleDeg)
        middle = (
            cls._UPPER_LENGTH * math.sin(knee),
            -cls._UPPER_LENGTH * math.cos(knee),
        )
        foot = (
            middle[0] + cls._LOWER_LENGTH * math.sin(knee + ankle),
            middle[1] - cls._LOWER_LENGTH * math.cos(knee + ankle),
        )
        return (0.0, 0.0), middle, foot

    def _buildCanvas(self) -> None:
        for value in (-0.5, -0.25, 0.0, 0.25, 0.5):
            px, py = self._toPixels(value, value)
            self._canvas.create_line(px, 9, px, 291, fill="#eeeeee")
            self._canvas.create_line(9, py, 291, py, fill="#eeeeee")

        cx, cy = self._toPixels(0.0, 0.0)
        self._canvas.create_line(cx, 9, cx, 291, fill="#bbbbbb", dash=(3, 4))
        self._canvas.create_line(9, cy, 291, cy, fill="#bbbbbb", dash=(3, 4))
        self._canvas.create_rectangle(
            cx - 32, cy - 12, cx + 32, cy - 6,
            fill="#b8b8b8", outline="",
        )
        self._canvas.create_text(27, 20, text="Rear", fill="#666666")
        self._canvas.create_text(268, 20, text="Front", fill="#666666")

        self._legItems = (
            self._canvas.create_line(
                0, 0, 0, 0, fill=self._LEG_COLOUR,
                width=6, capstyle=tk.ROUND,
            ),
            self._canvas.create_line(
                0, 0, 0, 0, fill=self._LEG_COLOUR,
                width=6, capstyle=tk.ROUND,
            ),
            *(
                self._canvas.create_oval(
                    0, 0, 0, 0, fill=self._LEG_COLOUR, outline="white"
                )
                for _ in range(3)
            ),
        )
        self._targetCross = (
            self._canvas.create_line(0, 0, 0, 0, fill="#D84040", width=2, state=tk.HIDDEN),
            self._canvas.create_line(0, 0, 0, 0, fill="#D84040", width=2, state=tk.HIDDEN),
        )

    def _drawLeg(
        self, kneeDeg: float | None = None, ankleDeg: float | None = None
    ) -> None:
        """Draw a joint-angle preview, not live measured hardware state."""
        if kneeDeg is None:
            kneeDeg = self._targets[JointId.KNEE]
        if ankleDeg is None:
            ankleDeg = self._targets[JointId.ANKLE]

        # Visualisation only: JC1 knee and ankle use the opposite sign.
        # Motor targets and their 0-100% slider mapping are unchanged.
        if self._limbId == LimbId.FRONT_LEFT:
            kneeDeg = -kneeDeg
            ankleDeg = -ankleDeg
        origin, middle, foot = self.calculateLegPoints(kneeDeg, ankleDeg)
        points = [self._toPixels(*p) for p in (origin, middle, foot)]
        self._canvas.coords(self._legItems[0], *points[0], *points[1])
        self._canvas.coords(self._legItems[1], *points[1], *points[2])
        for item, (px, py) in zip(self._legItems[2:], points):
            self._canvas.coords(item, px - 5, py - 5, px + 5, py + 5)
