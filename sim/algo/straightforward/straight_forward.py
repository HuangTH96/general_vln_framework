from typing import Optional

from sim.algo.straightforward.sf_observation import SFObservation
from sim.algo.straightforward.sf_action_adapter import SFAdapter, SFAction
from sim.algo.base.base_policy import BasePolicy
from sim.platform.sim_types import VelCmd

class StraightForward(BasePolicy):
    """前进 n 步后停止，用来验证整条链路。"""
    def __init__(self, n_steps=5):
        self.n_steps, self._i = n_steps, 0

    def reset(self, instruction):
        super().reset(instruction)
        self._i = 0

    def act(self, obs: SFObservation) -> Optional[SFAction]:
        if self._i >= self.n_steps:
            return None
        self._i += 1
        return SFAction(vx=1.0)