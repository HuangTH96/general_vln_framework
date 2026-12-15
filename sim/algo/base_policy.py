from abc import ABC, abstractmethod
from sim.sim_types import Observation, PolicyOutput

class BasePolicy(ABC):
    def reset(self, instruction: str) -> None:
        """每个 episode 开始时调用：清空历史、记录指令。"""
        self.instruction = instruction

    @abstractmethod
    def act(self, obs: Observation) -> PolicyOutput: ...