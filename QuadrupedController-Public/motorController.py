import asyncio
import math
from collections.abc import Mapping

import moteus


class MotorController:
    REFRESH_INTERVAL_S = 0.5
    WATCHDOG_TIMEOUT_S = 1.5
    RESPONSE_TIMEOUT_S = 2.0

    # Moteus output-limiting reason codes.  These can be present in position
    # mode without placing the motor into its fault mode.
    OUTPUT_LIMIT_CODES = frozenset(range(96, 107))

    def __init__(
        self,
        motorId: int,
        transport,
        velocityLimit: float = 0.10,
        accelLimit: float = 0.20,
        maximumTorque: float = 0.40,
    ) -> None:
        # Validate inputs
        if (
            isinstance(motorId, bool)
            or not isinstance(motorId, int)
            or not 1 <= motorId <= 126
        ):
            raise ValueError("Invalid motor ID")

        if not all(
            isinstance(value, (int, float))
            and not isinstance(value, bool)
            and math.isfinite(value)
            and value > 0
            for value in (velocityLimit, accelLimit, maximumTorque)
        ):
            raise ValueError("Motion limits must be positive and finite")

        # Create Moteus controller
        self._controller = moteus.Controller(
            id=motorId,
            transport=transport
        )

        # Motor configuration
        self._motorId = motorId
        self._velocityLimit = float(velocityLimit)
        self._accelLimit = float(accelLimit)
        self._maximumTorque = float(maximumTorque)

        # Internal state
        self._positionLimits: tuple[float, float] | None = None
        self._targetPosition: float | None = None
        self._refreshTask: asyncio.Task[None] | None = None

        self._lock = asyncio.Lock()
        self._closed = False
        self._refreshError: Exception | None = None
        self._lastOutputLimit: int | None = None

    async def getPositionLimits(self) -> tuple[float, float]:
        async with self._lock:
            self._checkReady()

            # Return cached limits
            if self._positionLimits is not None:
                return self._positionLimits

            # Open diagnostic communication
            stream = moteus.Stream(self._controller)

            await asyncio.wait_for(
                stream.write_message(b"tel stop"),
                self.RESPONSE_TIMEOUT_S
            )

            await asyncio.wait_for(
                stream.flush_read(),
                self.RESPONSE_TIMEOUT_S
            )

            # Read configuration helper
            async def readConfig(name: str) -> float:
                result = await asyncio.wait_for(
                    stream.command(
                        f"conf get {name}".encode("ascii"),
                        allow_any_response=True
                    ),
                    self.RESPONSE_TIMEOUT_S
                )

                return float(result.decode().strip())

            minimum = await readConfig("servopos.position_min")
            maximum = await readConfig("servopos.position_max")

            # Validate limits
            if not (
                math.isfinite(minimum)
                and math.isfinite(maximum)
                and minimum < maximum
            ):
                raise ValueError(
                    f"Motor {self._motorId}: invalid position limits"
                )

            # Cache limits
            self._positionLimits = (minimum, maximum)

            return self._positionLimits

    async def setPosition(self, position: float) -> None:
        # Validate position
        if (
            isinstance(position, bool)
            or not isinstance(position, (int, float))
            or not math.isfinite(position)
        ):
            raise ValueError("Invalid target position")

        async with self._lock:
            self._checkReady()

            if self._positionLimits is None:
                raise RuntimeError(
                    "Call getPositionLimits() before setPosition()"
                )

            minimum, maximum = self._positionLimits

            if not minimum <= position <= maximum:
                raise ValueError(
                    f"Motor {self._motorId}: target {position} "
                    f"outside limits ({minimum}, {maximum})"
                )

            # Send command immediately
            await self._sendPosition(float(position))

            # Save latest target
            self._targetPosition = float(position)

            # Start background refreshing if needed
            if (
                self._refreshTask is None
                or self._refreshTask.done()
            ):
                self._refreshTask = asyncio.create_task(
                    self._refreshPosition()
                )

    async def getPosition(self) -> float:
        async with self._lock:
            self._checkReady()

            # Query actual motor position
            reply = await asyncio.wait_for(
                self._controller.query(),
                self.RESPONSE_TIMEOUT_S
            )

            # Validate response
            self._validateReply(reply)

            position = reply.values.get(
                moteus.Register.POSITION
            )

            if (
                isinstance(position, bool)
                or not isinstance(position, (int, float))
                or not math.isfinite(position)
            ):
                raise RuntimeError(
                    f"Motor {self._motorId}: invalid position"
                )

            return float(position)

    async def release(self) -> None:
        async with self._lock:
            # Avoid releasing twice
            if self._closed:
                return

            # Prevent further commands
            self._closed = True
            self._targetPosition = None

            # Retrieve refresh task
            task = self._refreshTask
            self._refreshTask = None

        # Cancel background refreshing
        if task is not None:
            task.cancel()

            await asyncio.gather(
                task,
                return_exceptions=True
            )

        # Release motor torque
        async with self._lock:
            await asyncio.wait_for(
                self._controller.set_stop(),
                self.RESPONSE_TIMEOUT_S
            )

    def _checkReady(self) -> None:
        if self._closed:
            raise RuntimeError(
                f"Motor {self._motorId}: controller closed"
            )

        if self._refreshError is not None:
            raise RuntimeError(
                f"Motor {self._motorId}: refresh failed"
            ) from self._refreshError

    async def _sendPosition(self, position: float) -> None:
        # Send physical motor command
        reply = await asyncio.wait_for(
            self._controller.set_position(
                position=position,
                velocity=0.0,
                velocity_limit=self._velocityLimit,
                accel_limit=self._accelLimit,
                maximum_torque=self._maximumTorque,
                watchdog_timeout=self.WATCHDOG_TIMEOUT_S,
                query=True
            ),
            self.RESPONSE_TIMEOUT_S
        )

        self._validateReply(reply)

    def _validateReply(self, reply) -> None:
        if (
            reply is None
            or getattr(reply, "id", None) != self._motorId
            or not isinstance(
                getattr(reply, "values", None),
                Mapping
            )
        ):
            raise RuntimeError(
                f"Motor {self._motorId}: invalid response"
            )

        try:
            mode = moteus.Mode(
                reply.values[moteus.Register.MODE]
            )

            fault = reply.values[
                moteus.Register.FAULT
            ]

        except (KeyError, TypeError, ValueError) as error:
            raise RuntimeError(
                f"Motor {self._motorId}: invalid status"
            ) from error

        if isinstance(fault, bool) or not isinstance(fault, int):
            raise RuntimeError(
                f"Motor {self._motorId}: invalid fault register"
            )

        # In position mode, codes 96-106 describe what is limiting output.
        # They do NOT mean the controller has entered Moteus FAULT mode.
        isOutputLimited = (
            mode == moteus.Mode.POSITION
            and fault in self.OUTPUT_LIMIT_CODES
        )

        if (
            mode in (moteus.Mode.FAULT, moteus.Mode.TIMEOUT)
            or (fault != 0 and not isOutputLimited)
        ):
            raise RuntimeError(
                f"Motor {self._motorId}: "
                f"mode={mode}, fault={fault}"
            )

        # Report changes in output limitation without flooding the console at
        # every refresh. A limitation can still mean the joint isn't following
        # its target, so it should not be silently ignored.
        if isOutputLimited:
            if fault != self._lastOutputLimit:
                description = (
                    "commanded maximum torque" if fault == 102
                    else "output limitation"
                )
                print(
                    f"Motor {self._motorId}: output limited "
                    f"({description}, code={fault}); check loading "
                    "and joint calibration"
                )
            self._lastOutputLimit = fault
        else:
            self._lastOutputLimit = None

    async def _refreshPosition(self) -> None:
        try:
            while True:
                # Refresh every 0.5 seconds
                await asyncio.sleep(
                    self.REFRESH_INTERVAL_S
                )

                async with self._lock:
                    if (
                        self._closed
                        or self._targetPosition is None
                    ):
                        return

                    await self._sendPosition(
                        self._targetPosition
                    )

        except asyncio.CancelledError:
            raise

        except Exception as error:
            # Record failure and stop refreshing
            self._refreshError = error
            self._targetPosition = None

            print(
                f"Motor {self._motorId}: "
                f"background refresh failed: {error}"
            )

            # Attempt motor release
            try:
                async with self._lock:
                    await asyncio.wait_for(
                        self._controller.set_stop(),
                        self.RESPONSE_TIMEOUT_S
                    )

            except Exception as stopError:
                print(
                    f"Motor {self._motorId}: "
                    f"release failed: {stopError}"
                )
