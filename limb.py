import asyncio

from jointId import JointId
from joint import Joint


class Limb:
    def __init__(self):
        self._joints: dict[JointId, Joint] = {}
        
    def addJoint(self, jointId: JointId, joint: Joint) -> None:
        if jointId in self._joints:
            raise ValueError(f"Joint {jointId} already exists")

        self._joints[jointId] = joint

    async def executeTargets(self, targets: dict[JointId, float]) -> None:
        tasks = []
        
        for jointId, angle in targets.items():
            if jointId not in self._joints:
                print(f"Warning: Joint {jointId} does not exist")
                continue
            
            joint = self._joints[jointId]
            tasks.append(joint.setTarget(angle))
        
        await asyncio.gather(*tasks)

    async def getJointAngles(self) -> dict[JointId, float]:
        jointIds = list(self._joints.keys())
        
        results = await asyncio.gather(
            *(self._joints[jointId].getCurrentAngle()
              for jointId in jointIds)
        )

        return dict(zip(jointIds, results))

    async def stop(self) -> None:
        await asyncio.gather(
            *(joint.stop() for joint in self._joints.values())
        )

    async def close(self) -> None:
        results = await asyncio.gather(
            *(joint.close() for joint in self._joints.values()),
            return_exceptions=True
        )

        for result in results:
            if isinstance(result, BaseException):
                print(f"Error while closing joint: {result}")