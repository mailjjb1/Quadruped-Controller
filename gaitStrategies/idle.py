
from gaitStrategy import GaitStrategy
from gaitPhase import GaitPhase


class Idle(GaitStrategy):
    def __init__(self, phase: GaitPhase) -> None:
        self._phase = phase

    def getNextPhase(self) -> GaitPhase:
        return self._phase

    def reset(self) -> None:
        pass
