import asyncio
import tkinter as tk

import moteus_pi3hat

from gaitPhaseController import GaitPhaseController
from ikDragWindow import IkDragWindow
from jointId import JointId
from limbId import LimbId
from robot import Robot
from presetGaitPlayer import PresetGaitPlayer

# sudo -E .venv/bin/python main.py

PHASE_DURATION_S = 0.1
UI_REFRESH_S = 0.02
ENABLE_MOTION = False  # Preview only until motor directions/calibration are checked.


async def initialiseHardware() -> Robot:
    robot = Robot()
    try:
        transport = moteus_pi3hat.Pi3HatRouter(
            servo_bus_map={
                1: [9, 3, 2],    # JC1
                2: [4, 8, 12],   # JC2
            }
        )

        # Order here matters: (hip, knee, ankle).
        legConfigurations = {
            LimbId.FRONT_LEFT: (9, 3, 2),
            LimbId.FRONT_RIGHT: (4, 8, 12),
        }

        for limbId, (hipId, kneeId, ankleId) in legConfigurations.items():
            robot.addLimb(limbId)
            robot.addMotorJoint(limbId, JointId.HIP, hipId, transport, maximumTorque=8.0)
            robot.addMotorJoint(limbId, JointId.KNEE, kneeId, transport, maximumTorque=8.0)
            robot.addMotorJoint(limbId, JointId.ANKLE, ankleId, transport, maximumTorque=0.4)

        # getJointAngles() in main() loads and caches each motor's limits
        # through Joint.getCurrentAngle(), so no direct motor read is needed here.

        robot.initialise()
        return robot
    except BaseException:
        await robot.close()
        raise


def initialiseUI(startingAngles: dict) -> tuple[tk.Tk, list[IkDragWindow]]:
    root = tk.Tk()
    root.withdraw()
    windows = []
    try:
        for limbId, angles in startingAngles.items():
            windows.append(
                IkDragWindow(
                    parent=root,
                    limbId=limbId,
                    durationS=PHASE_DURATION_S,
                    startingAngles=angles,
                )
            )
        return root, windows
    except BaseException:
        root.destroy()
        raise


async def main() -> None:
    robot = None
    root = None
    phaseTask = None

    try:
        robot = await initialiseHardware()
        startingAngles = await robot.getJointAngles()
        print("Measured starting joint angles:", startingAngles)

        # main.py creates the windows once and hands all target handling to GPC.
        root, windows = initialiseUI(startingAngles)
        phaseController = GaitPhaseController(windows)
        presetPlayer = PresetGaitPlayer(
            root,
            {window.getLimbId(): window for window in windows}
        )
        del windows

        loop = asyncio.get_running_loop()
        nextPhaseAt = loop.time()

        # Startup is read-only. Commands are generated only when input changes.
        while True:
            root.update()
            if not any(isinstance(child, tk.Toplevel)
                       for child in root.winfo_children()):
                break

            if phaseTask is not None and phaseTask.done():
                await phaseTask  # Surface motor errors.
                phaseTask = None

            if phaseTask is None and loop.time() >= nextPhaseAt:
                phase = phaseController.generateIkPhase()
                if phase is not None:
                    nextPhaseAt = loop.time() + PHASE_DURATION_S
                    if ENABLE_MOTION:
                        print(f"Sending joint phase: {phase}")
                        phaseTask = asyncio.create_task(robot.executePhase(phase))
                    else:
                        print(f"Preview: {phase}")

            await asyncio.sleep(UI_REFRESH_S)

    finally:
        if phaseTask is not None:
            phaseTask.cancel()
            await asyncio.gather(phaseTask, return_exceptions=True)

        if robot is not None:
            await robot.close()

        if root is not None:
            try:
                root.destroy()
            except tk.TclError:
                pass


if __name__ == "__main__":
    asyncio.run(main())
