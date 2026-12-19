
from gaitPhase import GaitPhase
from gaitStrategy import GaitStrategy


class GaitPhaseFeeder:
    def __init__(
        self,
        initialStrategy: GaitStrategy,
        idleStrategy: GaitStrategy
    ) -> None:
        self._strategy = initialStrategy
        self._idleStrategy = idleStrategy
        self._pendingStrategy: GaitStrategy | None = None
        self._transitioning = False

    def setStrategy(self, strategy: GaitStrategy) -> None:
        if strategy is self._strategy and self._pendingStrategy is None:
            return

        # The latest request replaces the previous one
        self._pendingStrategy = strategy

    def getNextPhase(self) -> GaitPhase:
        if self._pendingStrategy is not None:
            if not self._transitioning:
                # First execute the Idle phase
                self._strategy = self._idleStrategy
                self._strategy.reset()
                self._transitioning = True
            else:
                # Then activate the requested strategy
                self._strategy = self._pendingStrategy
                self._strategy.reset()
                self._pendingStrategy = None
                self._transitioning = False

        return self._strategy.getNextPhase()
