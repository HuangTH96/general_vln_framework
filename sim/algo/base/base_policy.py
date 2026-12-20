""" 基础策略 

泛型编程：不同算法需要构建各自的观测和输出。

基础策略只实现重置指令，子类需要复写 act
"""

from abc import ABC, abstractmethod
from typing import TypeVar, Generic

ObsT = TypeVar('ObsT')
ActionT = TypeVar('ActionT')

class BasePolicy(ABC, Generic[ObsT,ActionT]):
    def reset(self, instruction: str) -> None:
        """每个 episode 开始时调用：清空历史、记录指令。"""
        self.instruction = instruction

    @abstractmethod
    def get_action(self, obs: ObsT) -> ActionT: ...