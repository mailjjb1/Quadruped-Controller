import math

from motorController import MotorController


class Joint:
    def __init__(self, controller: MotorController) -> None:
        self._controller = controller

    async def setTarget(self, angle: float) -> None:
        if not math.isfinite(angle):
            raise ValueError("Invalid joint angle")

        # Clamp to the physical joint range
        angle = max(-90.0, min(90.0, angle))

        # Get calibrated motor limits in rotations
        minimum, maximum = await self._controller.getPositionLimits()

        if not (
            math.isfinite(minimum)
            and math.isfinite(maximum)
            and minimum < maximum
        ):
            raise ValueError("Invalid motor position limits")

        # Convert degrees to motor rotations
        position = maximum - (
            (angle + 90.0) / 180.0
        ) * (maximum - minimum)

        # Prevent floating-point rounding from taking an endpoint just
        # outside its configured motor limits (e.g. -0.03600000000000003).
        position = max(minimum, min(maximum, position))

        await self._controller.setPosition(position)

    async def getCurrentAngle(self) -> float:
        minimum, maximum = await self._controller.getPositionLimits()

        if not (
            math.isfinite(minimum)
            and math.isfinite(maximum)
            and minimum < maximum
        ):
            raise ValueError("Invalid motor position limits")

        # Read actual motor position
        position = await self._controller.getPosition()

        # Convert motor rotations to degrees
        angle = (
            (maximum - position) / (maximum - minimum)
        ) * 180.0 - 90.0

        return angle

    async def stop(self) -> None:
        # Hold at the current measured angle
        angle = await self.getCurrentAngle()
        await self.setTarget(angle)

    async def close(self) -> None:
        # Release motor torque
        await self._controller.release()
