"""Preset asymmetric foot gait with a 2D path preview (no automatic hip sway).

This class queues foot targets through the existing IkDragWindow.setFootTarget()
method. GaitPhaseController and main.py remain responsible for converting those
window targets to motor commands. Hip targets are left untouched.
"""

import math
import tkinter as tk
from tkinter import ttk

from ikDragWindow import IkDragWindow
from limbId import LimbId


class PresetGaitPlayer:
    _NUM_STEPS = 20
    _INTERVAL_MS = 50

    # Physical prototype trajectory, in metres. Test without motor motion first.
    _PATH_CENTRE_X = 0.0
    _PATH_CENTRE_Y = -0.41
    _PATH_RADIUS_X = 0.10
    _PATH_RADIUS_Y_TOP = 0.050
    _PATH_RADIUS_Y_BOTTOM = 0.003

    # Same 300x300 canvas, origin and metres-to-pixels scale as IkDragWindow.
    _PREVIEW_SIZE = 300
    _PREVIEW_SCALE = 230  # pixels per metre
    _PREVIEW_CX = 150
    _PREVIEW_CY = 150

    def __init__(self, root: tk.Tk, windows: dict[LimbId, IkDragWindow]) -> None:
        if not windows:
            raise ValueError("No IK windows configured")

        self._root = root
        self._windows = dict(windows)
        self._playing = False
        self._step = 0
        self._afterId: str | None = None
        self._previewMarkers: dict[LimbId, int] = {}

        # A half-cycle offset makes the two front legs alternate.
        self._offsets = {
            LimbId.FRONT_LEFT: 0,
            LimbId.FRONT_RIGHT: 10,
            LimbId.BACK_LEFT: 10,
            LimbId.BACK_RIGHT: 0,
        }

        # main.py creates this root but keeps it hidden.
        root.title("Preset Gait Player")
        controls = ttk.Frame(root, padding=12)
        controls.pack()

        ttk.Button(
            controls, text="Play Preset Strategy", command=self.play
        ).pack(pady=(0, 8))
        ttk.Button(
            controls, text="Stop Playback", command=self.stop
        ).pack()

        ttk.Label(controls, text="Preset foot path (X/Y, metres)").pack(pady=(12, 3))
        self._canvas = tk.Canvas(
            controls, width=self._PREVIEW_SIZE, height=self._PREVIEW_SIZE, bg="white",
            highlightthickness=1, highlightbackground="#cccccc",
        )
        self._canvas.pack()
        self._previewStatus = tk.StringVar(value="Ready — showing step 1")
        ttk.Label(controls, textvariable=self._previewStatus).pack(pady=(6, 0))
        ttk.Label(
            controls,
            text=f"Teal: FL/BR     Orange: FR/BL     •     {self._INTERVAL_MS} ms per step",
        ).pack(pady=(3, 0))
        self._drawPathPreview()
        self._updatePathPreview(0)
        self._previewStatus.set("Ready — showing step 1")
        root.deiconify()

    def play(self) -> None:
        """Start the preset foot trajectory without changing hip targets."""
        self.stop()
        self._playing = True
        self._step = 0
        self._advance()

    def stop(self) -> None:
        """Stop scheduling foot targets; hold the last requested joint pose."""
        self._playing = False
        if self._afterId is not None:
            self._root.after_cancel(self._afterId)
            self._afterId = None

    def _getFootTarget(self, limbId: LimbId, step: float) -> tuple[float, float]:
        """Return a point on the gait path in metres, offset for this leg."""
        offset = self._offsets.get(limbId, 0)
        # Clockwise: the lower half travels backward relative to the body.
        angle = -2 * math.pi * ((step + offset) % self._NUM_STEPS) / self._NUM_STEPS
        sine = math.sin(angle)
        x = self._PATH_CENTRE_X + self._PATH_RADIUS_X * math.cos(angle)
        y_radius = self._PATH_RADIUS_Y_TOP if sine >= 0 else self._PATH_RADIUS_Y_BOTTOM
        y = self._PATH_CENTRE_Y + y_radius * sine
        return x, y

    def _toPreviewPixels(self, x: float, y: float) -> tuple[float, float]:
        """Convert a foot target into canvas coordinates."""
        return (
            self._PREVIEW_CX + x * self._PREVIEW_SCALE,
            self._PREVIEW_CY - y * self._PREVIEW_SCALE,
        )

    def _drawPathPreview(self) -> None:
        """Draw the actual gait curve and the scheduled foot target positions."""
        self._canvas.create_line(9, self._PREVIEW_CY, 291, self._PREVIEW_CY,
                                 fill="#dddddd", dash=(3, 4))
        self._canvas.create_line(self._PREVIEW_CX, 9, self._PREVIEW_CX, 291,
                                 fill="#dddddd", dash=(3, 4))
        self._canvas.create_text(267, self._PREVIEW_CY + 13, text="+X →", fill="#666666")
        self._canvas.create_text(self._PREVIEW_CX + 22, 15, text="+Y ↑", fill="#666666")

        # Use the same calculation as the foot gait to draw the path.
        pathPoints = []
        for i in range(self._NUM_STEPS * 8 + 1):
            x, y = self._getFootTarget(LimbId.FRONT_LEFT, i / 8)
            pathPoints.extend(self._toPreviewPixels(x, y))
        self._canvas.create_line(*pathPoints, fill="#2563EB", width=2)

        for step in range(self._NUM_STEPS):
            x, y = self._getFootTarget(LimbId.FRONT_LEFT, step)
            px, py = self._toPreviewPixels(x, y)
            self._canvas.create_oval(
                px - 2, py - 2, px + 2, py + 2,
                fill="#777777", outline="",
            )

        for limbId in self._windows:
            colour = "#008C80" if self._offsets.get(limbId, 0) == 0 else "#D97706"
            self._previewMarkers[limbId] = self._canvas.create_oval(
                0, 0, 0, 0, fill=colour, outline="white", width=2,
            )

    def _updatePathPreview(self, step: int) -> None:
        """Show the foot target requested for each leg on the current step."""
        for limbId, marker in self._previewMarkers.items():
            x, y = self._getFootTarget(limbId, step)
            px, py = self._toPreviewPixels(x, y)
            self._canvas.coords(marker, px - 5, py - 5, px + 5, py + 5)
        self._previewStatus.set(f"Step {step + 1} / {self._NUM_STEPS}")

    def _advance(self) -> None:
        """Queue foot targets for the current step and schedule the next."""
        if not self._playing:
            return

        for limbId, window in self._windows.items():
            x, y = self._getFootTarget(limbId, self._step)
            window.setFootTarget(x, y)
        self._updatePathPreview(self._step)

        self._step = (self._step + 1) % self._NUM_STEPS
        self._afterId = self._root.after(self._INTERVAL_MS, self._advance)
