""" 策略的动作空间

泛型编程：每个算法都需要构建自己的动作数据类型，并在动作空间中，将高维动作转变成 VelCmd 指令
"""
from abc import ABC, abstractmethod
# from queue import Queue
from collections import deque
from typing import TypeVar, Generic, Optional

from sim.platform.sim_types import VelCmd

ActionT = TypeVar('ActionT')    # 策略的直接输出，应该和Prompt一致
class BaseActionAdapter(ABC, Generic[ActionT]):
    """ 基础的策略输出

    将算法输出 ActT 转换为可执行的 VelCmd 队列
    
    Attributes:
        _cmd_queue:      按顺序保存速度指令输出，遵循FIFO规则:   [VelCmd1, VelCmd2, VelCmd3,...]
    
    """
    def __init__(self):
        self._cmd_queue: deque[VelCmd] = deque()

    def reset(self) -> None:
        self._cmd_queue.clear()

    def push(self, action: ActionT) -> None:
        self._cmd_queue.append(self.to_vel_cmd(action))

    def is_empty(self) -> bool:
        return not (len(self._cmd_queue) > 0)

    def pop(self) -> VelCmd:
        return self._cmd_queue.popleft()

    @abstractmethod
    def to_vel_cmd(self, action: ActionT): 
        """ 将Policy的输出依次转变成 VelCmd """
