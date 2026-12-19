from dataclasses import dataclass
from limbId import LimbId
from jointId import JointId

@dataclass
class GaitPhase:
    targets: dict[LimbId, dict[JointId, float]]
    durationS: float