#!/usr/bin/env python3
"""Six-motor pi3hat joint-limit calibration GUI for the ENGG3600 quadruped.

No motion commands are sent. Every motor is STOPPED, so the robot must be
mechanically supported. Capturing a bound only stages it in the GUI; saving
requires an explicit confirmation and calls 'conf write'.

This is *joint-position limit* calibration, NOT electrical/encoder calibration
or a fix for an inconsistent absolute position reference after power cycling.

Run: sudo -E .venv/bin/python moteus_calibration_gui.py
Close main.py and tview first.
"""

import asyncio
import math
import threading
import tkinter as tk
from concurrent.futures import Future
from tkinter import messagebox, ttk

import moteus
import moteus_pi3hat


# Exact mapping from this project's main.py; (bus, limb, joint).
MOTORS = {
    9: (1, "Front Left", "Hip"),
    3: (1, "Front Left", "Knee"),
    2: (1, "Front Left", "Ankle"),
    4: (2, "Front Right", "Hip"),
    8: (2, "Front Right", "Knee"),
    12: (2, "Front Right", "Ankle"),
}
BUS_MAP = {1: [9, 3, 2], 2: [4, 8, 12]}
TIMEOUT_S = 3.0
SAVE_TIMEOUT_S = 8.0
POLL_MS = 750
MIN_SPAN_REV = 0.02


def valid_number(value: str) -> float:
    result = float(value)
    if not math.isfinite(result):
        raise ValueError("Limit must be a finite number of motor output revolutions")
    return result


def write_order(old_min, old_max, new_min, new_max):
    """Choose a valid intermediate range when *both* limits must shift.

    If a proposed min is above the old max, expand the max first;
    if the proposed max is below the old min, lower the min first.
    """
    if not new_min < new_max:
        raise ValueError("The minimum must be smaller than the maximum")
    if new_max - new_min < MIN_SPAN_REV:
        raise ValueError(f"The new range must span at least {MIN_SPAN_REV:g} rev")
    if new_min >= old_max:
        return ("max", "min")
    return ("min", "max")


class Hardware:
    """All hardware operations run sequentially on the worker event loop."""

    def __init__(self):
        transport = moteus_pi3hat.Pi3HatRouter(servo_bus_map=BUS_MAP)
        self.controllers = {
            mid: moteus.Controller(id=mid, transport=transport) for mid in MOTORS
        }
        self.streams = {
            mid: moteus.Stream(self.controllers[mid]) for mid in MOTORS
        }
        self.prepared = set()
        self.lock = asyncio.Lock()
        self.stopped = set()

    async def _stop_unlocked(self, mid):
        await asyncio.wait_for(self.controllers[mid].set_stop(), TIMEOUT_S)
        self.stopped.add(mid)

    async def _command_unlocked(self, mid, text, *, get=False, timeout=TIMEOUT_S):
        stream = self.streams[mid]
        if mid not in self.prepared:
            await asyncio.wait_for(stream.write_message(b"tel stop"), TIMEOUT_S)
            await asyncio.wait_for(stream.flush_read(), TIMEOUT_S)
            self.prepared.add(mid)
        result = await asyncio.wait_for(
            stream.command(text.encode("ascii"), allow_any_response=get),
            timeout,
        )
        return result.decode("ascii", errors="replace").strip()

    async def _config_unlocked(self, mid, name):
        reply = await self._command_unlocked(mid, "conf get " + name, get=True)
        result = float(reply)
        if not math.isfinite(result):
            raise RuntimeError(f"Motor {mid}: {name} is not finite")
        return result

    async def _limits_unlocked(self, mid):
        return (
            await self._config_unlocked(mid, "servopos.position_min"),
            await self._config_unlocked(mid, "servopos.position_max"),
        )

    async def _position_unlocked(self, mid):
        response = await asyncio.wait_for(self.controllers[mid].query(), TIMEOUT_S)
        if response is None or getattr(response, "id", None) != mid:
            raise RuntimeError(f"Motor {mid}: no valid position reply")
        value = response.values.get(moteus.Register.POSITION)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise RuntimeError(f"Motor {mid}: invalid position")
        return float(value)

    async def initialise(self):
        """STOP each motor, then read available motors independently."""
        snapshots = {}
        async with self.lock:
            for mid in MOTORS:
                try:
                    await self._stop_unlocked(mid)
                    low, high = await self._limits_unlocked(mid)
                    position = await self._position_unlocked(mid)
                    snapshots[mid] = {"position": position, "min": low, "max": high}
                except Exception as exc:
                    snapshots[mid] = {"error": str(exc)}
        return snapshots

    async def all_positions(self):
        positions = {}
        async with self.lock:
            for mid in MOTORS:
                if mid not in self.stopped:
                    continue
                try:
                    positions[mid] = {"position": await self._position_unlocked(mid)}
                except Exception as exc:
                    positions[mid] = {"error": str(exc)}
        return positions

    async def capture_position(self, mid):
        async with self.lock:
            if mid not in self.stopped:
                raise RuntimeError(f"Motor {mid} has not acknowledged STOP")
            await self._stop_unlocked(mid)
            return await self._position_unlocked(mid)

    async def refresh_one(self, mid):
        async with self.lock:
            await self._stop_unlocked(mid)
            low, high = await self._limits_unlocked(mid)
            position = await self._position_unlocked(mid)
            return {"position": position, "min": low, "max": high}

    async def save_bounds(self, mid, new_min, new_max, expected_min, expected_max):
        """Stop, check saved baseline, write RAM, verify, then conf write."""
        if not all(math.isfinite(v) for v in (new_min, new_max, expected_min, expected_max)):
            raise ValueError("All limit values must be finite")
        order = write_order(expected_min, expected_max, new_min, new_max)
        async with self.lock:
            if mid not in self.stopped:
                raise RuntimeError(f"Motor {mid} has not acknowledged STOP")
            await self._stop_unlocked(mid)
            current_min, current_max = await self._limits_unlocked(mid)
            if not (
                math.isclose(current_min, expected_min, rel_tol=0, abs_tol=2e-6)
                and math.isclose(current_max, expected_max, rel_tol=0, abs_tol=2e-6)
            ):
                raise RuntimeError(
                    "Firmware limits changed since they were displayed. "
                    "Refresh this motor before saving."
                )
            values = {"min": new_min, "max": new_max}
            names = {
                "min": "servopos.position_min",
                "max": "servopos.position_max",
            }
            changed = False
            # Nothing is written until the GUI has confirmed the change.
            # Apply both bounds in an order that preserves min < max.
            for bound in order:
                target = values[bound]
                existing = current_min if bound == "min" else current_max
                if math.isclose(target, existing, rel_tol=0, abs_tol=1e-10):
                    continue
                await self._command_unlocked(mid, f"conf set {names[bound]} {target:.10g}")
                changed = True
            if not changed:
                return await self.refresh_one_unlocked(mid)
            observed_min, observed_max = await self._limits_unlocked(mid)
            if not (
                math.isclose(observed_min, new_min, rel_tol=0, abs_tol=2e-6)
                and math.isclose(observed_max, new_max, rel_tol=0, abs_tol=2e-6)
            ):
                raise RuntimeError(
                    "RAM readback differs from requested bounds. No conf write "
                    "was sent; inspect and restore settings before proceeding."
                )
            # Writes the whole active configuration to nonvolatile storage.
            await self._command_unlocked(mid, "conf write", timeout=SAVE_TIMEOUT_S)
            return await self.refresh_one_unlocked(mid)

    async def refresh_one_unlocked(self, mid):
        low, high = await self._limits_unlocked(mid)
        position = await self._position_unlocked(mid)
        return {"position": position, "min": low, "max": high}

    async def stop_all(self):
        result = {}
        async with self.lock:
            for mid in MOTORS:
                try:
                    await self._stop_unlocked(mid)
                    result[mid] = True
                except Exception as exc:
                    result[mid] = str(exc)
        return result


class Worker:
    def __init__(self):
        self.loop = None
        self.hardware = None
        self.error = None
        self.ready = threading.Event()
        self.thread = threading.Thread(target=self._run, name="moteus-gui", daemon=True)
        self.thread.start()
        if not self.ready.wait(8):
            raise RuntimeError("Timed out starting Pi3Hat worker")
        if self.error:
            raise RuntimeError(f"Cannot initialise Pi3Hat: {self.error}")

    def _run(self):
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)
        try:
            self.hardware = Hardware()
        except Exception as exc:
            self.error = exc
            self.ready.set()
            self.loop.close()
            return
        self.ready.set()
        self.loop.run_forever()
        self.loop.close()

    def submit(self, coro) -> Future:
        return asyncio.run_coroutine_threadsafe(coro, self.loop)

    def shutdown(self):
        self.loop.call_soon_threadsafe(self.loop.stop)


class MotorPanel:
    def __init__(self, parent, mid, capture_callback, save_callback, refresh_callback, reset_callback):
        self.mid = mid
        self.saved = None
        bus, leg, joint = MOTORS[mid]
        self.frame = ttk.LabelFrame(parent, text=f"{leg}  /  {joint}   •   ID {mid} (JC{bus})", padding=10)
        self.position_text = tk.StringVar(value="Live: connecting…")
        self.stored_text = tk.StringVar(value="Stored: —")
        self.min_text = tk.StringVar()
        self.max_text = tk.StringVar()
        self.note_text = tk.StringVar(value="")

        ttk.Label(self.frame, textvariable=self.position_text, font=("TkDefaultFont", 10, "bold")).grid(
            row=0, column=0, columnspan=3, sticky="w", pady=(0, 3)
        )
        ttk.Label(self.frame, textvariable=self.stored_text).grid(
            row=1, column=0, columnspan=3, sticky="w", pady=(0, 6)
        )
        ttk.Label(self.frame, text="Min (rev)").grid(row=2, column=0, sticky="w")
        ttk.Entry(self.frame, textvariable=self.min_text, width=15).grid(row=2, column=1, sticky="ew", padx=5)
        self.capture_min = ttk.Button(self.frame, text="Set current as Min", command=lambda: capture_callback(mid, "min"))
        self.capture_min.grid(row=2, column=2, sticky="ew", padx=(3, 0))
        ttk.Label(self.frame, text="Max (rev)").grid(row=3, column=0, sticky="w", pady=(5, 0))
        ttk.Entry(self.frame, textvariable=self.max_text, width=15).grid(row=3, column=1, sticky="ew", padx=5, pady=(5, 0))
        self.capture_max = ttk.Button(self.frame, text="Set current as Max", command=lambda: capture_callback(mid, "max"))
        self.capture_max.grid(row=3, column=2, sticky="ew", padx=(3, 0), pady=(5, 0))
        buttons = ttk.Frame(self.frame)
        buttons.grid(row=4, column=0, columnspan=3, sticky="w", pady=(9, 0))
        self.save_button = ttk.Button(buttons, text="Save limits to motor", command=lambda: save_callback(mid))
        self.save_button.pack(side="left", padx=(0, 6))
        self.reset_button = ttk.Button(buttons, text="Undo edits", command=lambda: reset_callback(mid))
        self.reset_button.pack(side="left", padx=(0, 6))
        self.refresh_button = ttk.Button(buttons, text="Read settings", command=lambda: refresh_callback(mid))
        self.refresh_button.pack(side="left")
        ttk.Label(self.frame, textvariable=self.note_text, foreground="#745000").grid(
            row=5, column=0, columnspan=3, sticky="w", pady=(5, 0)
        )
        self.frame.grid_columnconfigure(1, weight=1)
        self.frame.grid_columnconfigure(2, weight=1)
        self.enable(False)

    def enable(self, value):
        state = "normal" if value else "disabled"
        for button in (self.capture_min, self.capture_max, self.save_button, self.reset_button, self.refresh_button):
            button.configure(state=state)

    def set_position(self, position):
        self.position_text.set(f"Live: {position:+.6f} rev    ({position*360:+.2f}°)")

    def load(self, data):
        low, high = data["min"], data["max"]
        self.saved = (low, high)
        self.stored_text.set(f"Saved on motor:  Min {low:+.6f}   Max {high:+.6f} rev")
        self.min_text.set(f"{low:.7f}")
        self.max_text.set(f"{high:.7f}")
        self.set_position(data["position"])
        self.note_text.set("Ready · Changes are staged until saved")
        self.enable(True)

    def display_error(self, msg):
        self.position_text.set("Not connected / unable to read")
        self.note_text.set(msg[:72])
        self.enable(False)

    def changed(self):
        if self.saved is None:
            return False
        try:
            return (
                not math.isclose(valid_number(self.min_text.get()), self.saved[0], rel_tol=0, abs_tol=1e-8)
                or not math.isclose(valid_number(self.max_text.get()), self.saved[1], rel_tol=0, abs_tol=1e-8)
            )
        except (ValueError, OverflowError):
            return True


class CalibrationWindow:
    def __init__(self, root):
        self.root = root
        self.root.title("Quadruped Moteus Joint Calibration — JC1 / JC2")
        self.busy = None
        self.callback = None
        self.on_error = None
        self.closing = False
        self.panels = {}
        self.worker = None

        self.status = tk.StringVar(value="Starting hardware connection…")
        top = ttk.Frame(root, padding=(14, 12))
        top.pack(fill="x")
        ttk.Label(top, text="Six-motor joint limit calibration", font=("TkDefaultFont", 14, "bold")).pack(anchor="w")
        ttk.Label(
            top,
            text="Support the robot before opening. Motors are STOPPED (no holding torque). "
                 "Move joints by hand to SAFE endpoints, not hard stops.",
            foreground="#8b3f00", wraplength=930,
        ).pack(anchor="w", pady=(4, 0))
        ttk.Label(top, text="Click Set current as Min/Max to stage a fresh reading, then Save limits to motor.",
                  wraplength=930).pack(anchor="w", pady=(3, 0))

        wrapper = ttk.Frame(root)
        wrapper.pack(fill="both", expand=True, padx=10)
        self.canvas = tk.Canvas(wrapper, highlightthickness=0)
        scrollbar = ttk.Scrollbar(wrapper, orient="vertical", command=self.canvas.yview)
        self.canvas.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side="right", fill="y")
        self.canvas.pack(side="left", fill="both", expand=True)
        self.content = ttk.Frame(self.canvas)
        self.canvas_window = self.canvas.create_window((0, 0), window=self.content, anchor="nw")
        self.content.bind("<Configure>", lambda _event: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.bind("<Configure>", self._canvas_resized)
        self.columns = 2 if root.winfo_screenwidth() >= 940 else 1
        self.content.grid_columnconfigure(0, weight=1)
        if self.columns == 2:
            self.content.grid_columnconfigure(1, weight=1)
        for i, mid in enumerate(MOTORS):
            panel = MotorPanel(self.content, mid, self.capture, self.save, self.refresh_one, self.reset_one)
            panel.frame.grid(row=i // self.columns, column=i % self.columns,
                             sticky="nsew", padx=6, pady=5)
            self.panels[mid] = panel

        bottom = ttk.Frame(root, padding=(14, 8))
        bottom.pack(fill="x")
        ttk.Label(bottom, textvariable=self.status, wraplength=980).pack(side="left", fill="x", expand=True)
        self.refresh_button = ttk.Button(bottom, text="Refresh all", command=self.refresh_all)
        self.refresh_button.pack(side="right", padx=(6, 0))
        self.refresh_button.configure(state="disabled")

        root.update_idletasks()
        root.geometry(f"{min(1060, max(550, root.winfo_screenwidth()-60))}x"
                      f"{min(790, max(470, root.winfo_screenheight()-70))}")
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(50, self.pump)
        self.root.after(POLL_MS, self.poll)
        self.root.after(100, self.connect)

    def _canvas_resized(self, event):
        self.canvas.itemconfigure(self.canvas_window, width=event.width)

    def connect(self):
        if not messagebox.askokcancel(
            "Robot must be supported",
            "Close main.py and tview first.\n\n"
            "All six motors will be sent STOP commands and will NOT hold the legs.\n"
            "The robot must be securely supported, with hands clear of pinch points.\n\n"
            "Proceed?", parent=self.root,
        ):
            self.root.destroy()
            return
        try:
            self.worker = Worker()
        except Exception as exc:
            messagebox.showerror("Cannot connect", str(exc), parent=self.root)
            self.root.destroy()
            return
        self.submit(self.worker.hardware.initialise(), self.initialised, "Stopping and reading six motors…")

    def submit(self, coroutine, callback, description=None, on_error=None):
        if self.worker is None or self.closing or self.busy is not None:
            coroutine.close()
            if description and not self.closing:
                self.status.set("Busy — complete the current operation first")
            return
        self.callback = callback
        self.on_error = on_error
        self.busy = self.worker.submit(coroutine)
        if description:
            self.status.set(description)

    def pump(self):
        if self.busy is not None and self.busy.done():
            future = self.busy
            callback = self.callback
            on_error = self.on_error
            self.busy = None
            self.callback = None
            self.on_error = None
            try:
                result = future.result()
                if callback:
                    callback(result)
            except Exception as exc:
                if on_error:
                    on_error(exc)
                else:
                    self.status.set(f"Error: {exc}")
                    messagebox.showerror("Motor calibration", str(exc), parent=self.root)
        if self.root.winfo_exists():
            self.root.after(50, self.pump)

    def initialised(self, data):
        connected = 0
        for mid, info in data.items():
            if "error" in info:
                self.panels[mid].display_error(info["error"])
            else:
                self.panels[mid].load(info)
                connected += 1
        self.refresh_button.configure(state="normal")
        self.status.set(f"Connected to {connected}/6 motors. Moves are never commanded by this tool.")

    def poll(self):
        if not self.closing and self.worker and not self.busy:
            self.submit(self.worker.hardware.all_positions(), self.update_positions,
                        on_error=lambda error: self.status.set(f"Position refresh error: {error}"))
        if self.root.winfo_exists():
            self.root.after(POLL_MS, self.poll)

    def update_positions(self, data):
        for mid, info in data.items():
            panel = self.panels[mid]
            if "position" in info:
                panel.set_position(info["position"])
            else:
                panel.position_text.set(f"Live: read failed ({info['error'][:45]})")

    def capture(self, mid, bound):
        panel = self.panels[mid]
        if panel.saved is None:
            return
        def completed(position):
            panel.set_position(position)
            (panel.min_text if bound == "min" else panel.max_text).set(f"{position:.7f}")
            panel.note_text.set(f"Captured {bound} · NOT saved yet")
            self.status.set(f"Motor {mid}: captured current position as {bound}. Review then Save limits to motor.")
        self.submit(self.worker.hardware.capture_position(mid), completed,
                    f"Capturing motor {mid} {bound} from a fresh reading…")

    def reset_one(self, mid):
        panel = self.panels[mid]
        if panel.saved is None:
            return
        low, high = panel.saved
        panel.min_text.set(f"{low:.7f}")
        panel.max_text.set(f"{high:.7f}")
        panel.note_text.set("Reverted staged edits; firmware unchanged")

    def refresh_one(self, mid):
        panel = self.panels[mid]
        if panel.changed() and not messagebox.askyesno(
            "Discard staged changes?", f"Discard the unsaved edits for motor {mid}?",
            parent=self.root,
        ):
            return
        self.submit(self.worker.hardware.refresh_one(mid),
                    lambda info: self._load_one(mid, info),
                    f"Reading motor {mid} settings…")

    def _load_one(self, mid, info):
        self.panels[mid].load(info)
        self.status.set(f"Motor {mid}: saved limits read from firmware")

    def refresh_all(self):
        changed = [mid for mid, panel in self.panels.items() if panel.changed()]
        if changed and not messagebox.askyesno(
            "Discard staged changes?",
            f"Discard unsaved edits on motors {changed} and read firmware settings again?",
            parent=self.root,
        ):
            return
        self.submit(self.worker.hardware.initialise(), self.initialised,
                    "Re-reading all motor settings…")

    def save(self, mid):
        panel = self.panels[mid]
        if panel.saved is None:
            return
        try:
            low = valid_number(panel.min_text.get())
            high = valid_number(panel.max_text.get())
            write_order(*panel.saved, low, high)
        except (ValueError, OverflowError) as exc:
            messagebox.showerror("Invalid joint limits", str(exc), parent=self.root)
            return
        old_low, old_high = panel.saved
        if math.isclose(old_low, low, rel_tol=0, abs_tol=1e-8) and math.isclose(old_high, high, rel_tol=0, abs_tol=1e-8):
            self.status.set(f"Motor {mid}: no changes to save")
            return
        if not messagebox.askyesno(
            "Confirm persistent firmware write",
            f"Motor {mid}: {MOTORS[mid][1]} {MOTORS[mid][2]}\n\n"
            f"OLD  Min {old_low:+.6f}   Max {old_high:+.6f} rev\n"
            f"NEW  Min {low:+.6f}   Max {high:+.6f} rev\n\n"
            "The motor will be STOPPED (no holding torque).\n"
            "This writes the ACTIVE Moteus configuration to flash using 'conf write'.\n"
            "It does not move the joint or repair encoder reference drift.\n\n"
            "Save these limits?", parent=self.root,
        ):
            return

        def saved(info):
            self.panels[mid].load(info)
            self.panels[mid].note_text.set("Save acknowledged · verify after power cycle")
            self.status.set(f"Motor {mid}: saved and read back Min {info['min']:+.6f}, Max {info['max']:+.6f} rev")

        def failed(error):
            self.status.set(f"Motor {mid}: save failed: {error}")
            messagebox.showerror(
                "Save NOT confirmed",
                f"Motor {mid}: {error}\n\n"
                "A configuration error can leave RAM values partly changed. "
                "Do not run the robot until you have checked both bounds in tview.",
                parent=self.root,
            )

        self.submit(self.worker.hardware.save_bounds(mid, low, high, old_low, old_high),
                    saved, f"Writing motor {mid} limits to nonvolatile memory…", on_error=failed)

    def close(self):
        if self.busy is not None:
            self.status.set("Please finish the current operation before closing")
            return
        if self.worker is None:
            self.root.destroy()
            return
        # Shutdown is non-blocking. STOP all motors again before exiting.
        self.submit(self.worker.hardware.stop_all(), self.finished,
                    "Stopping all motors before exit…")

    def finished(self, result):
        failed = [mid for mid, status in result.items() if status is not True]
        if failed:
            messagebox.showwarning("STOP unconfirmed",
                                   f"STOP not acknowledged by motors: {failed}. "
                                   "Keep the robot supported.", parent=self.root)
        self.closing = True
        self.worker.shutdown()
        self.root.destroy()


def main():
    root = tk.Tk()
    try:
        CalibrationWindow(root)
        root.mainloop()
    except Exception as exc:
        try:
            messagebox.showerror("Moteus GUI", str(exc), parent=root)
        finally:
            root.destroy()
        raise


if __name__ == "__main__":
    main()
