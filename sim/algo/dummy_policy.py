from sim.algo.base_policy import BasePolicy
from sim.sim_types import Observation, PolicyOutput, VelCmd

class DummyPolicy(BasePolicy):
    """前进 n 步后停止，用来验证整条链路。"""
    def __init__(self, n_steps=5, speed=1.0):
        self.n_steps, self.speed, self._i = n_steps, speed, 0

    def reset(self, instruction):
        super().reset(instruction)
        self._i = 0

    def act(self, obs: Observation) -> PolicyOutput:
        if self._i >= self.n_steps:
            return PolicyOutput(cmd=None, done=True)
        self._i += 1
        return PolicyOutput(cmd=VelCmd(self.speed, 0.0, 0.0, 0.0, 1.0))