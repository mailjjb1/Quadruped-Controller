import asyncio

from jointId import JointId
from limbId import LimbId
from limb import Limb
from joint import Joint
from gaitPhase import GaitPhase
from motorController import MotorController

class Robot:
    def __init__(self) -> None:
        self._limbs: dict[LimbId, Limb] = {}
        self._initialised = False
        
    def addLimb(self, limbId: LimbId) -> None:
        if self._initialised:
            raise RuntimeError("Robot already initialised")
        
        if limbId in self._limbs:
            raise ValueError("Limb already exists")
        
        self._limbs[limbId] = Limb()
        
    def addJoint(self, limbId: LimbId, jointId: JointId, controller) -> None:
        if self._initialised:
            raise RuntimeError("Robot already initialised")

        if limbId not in self._limbs:
            raise ValueError(f"Limb {limbId} does not exist")

        joint = Joint(controller)

        self._limbs[limbId].addJoint(jointId, joint)

    def addMotorJoint(
        self,
        limbId: LimbId,
        jointId: JointId,
        motorId: int,
        transport,
        maximumTorque: float = 0.4
    ) -> None:

        controller = MotorController(
            motorId,
            transport,
            maximumTorque=maximumTorque
        )

        self.addJoint(limbId, jointId, controller)
    
    async def executePhase(self, phase: GaitPhase) -> None:
        if not self._initialised:
            raise RuntimeError("Robot not initialised")
        
        if phase.durationS < 0:
            raise ValueError("Invalid phase duration")
        
        tasks = []
        
        for limbId, targets in phase.targets.items():
            if limbId not in self._limbs:
                print(f"Warning: Limb {limbId} does not exist")
                continue
            
            limb = self._limbs[limbId]
            tasks.append(limb.executeTargets(targets))
        
        # Send commands to all relevant limbs concurrently
        await asyncio.gather(*tasks)

        # Wait before accepting the next sequential phase
        await asyncio.sleep(phase.durationS)
    
    async def getJointAngles(self, limbId: LimbId | None = None) -> dict:
        # Case 1: A specific limb was requested
        if limbId is not None:
            if limbId not in self._limbs:
                raise ValueError(f"Unknown limb: {limbId}")

            return await self._limbs[limbId].getJointAngles()

        # Case 2: Retrieve angles from all limbs
        limbIds = list(self._limbs.keys())

        results = await asyncio.gather(
            *(self._limbs[id].getJointAngles() for id in limbIds)
        )

        return dict(zip(limbIds, results))
    
    def initialise(self) -> None:
        if self._initialised:
            raise RuntimeError("Robot already initialised")

        if not self._limbs:
            raise RuntimeError("No limbs have been added")

        self._initialised = True
    
    async def stop(self) -> None:
        if not self._initialised:
            return

        await asyncio.gather(
            *(limb.stop() for limb in self._limbs.values())
        )
    
    async def close(self) -> None:
        self._initialised = False

        results = await asyncio.gather(
            *(limb.close() for limb in self._limbs.values()),
            return_exceptions=True
        )

        for result in results:
            if isinstance(result, BaseException):
                print(f"Error while closing limb: {result}")

