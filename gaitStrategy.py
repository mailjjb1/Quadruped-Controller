
from abc import ABC, abstractmethod

from gaitPhase import GaitPhase


class GaitStrategy(ABC):

    @abstractmethod
    def getNextPhase(self) -> GaitPhase:
        pass

    @abstractmethod
    def reset(self) -> None:
        pass
