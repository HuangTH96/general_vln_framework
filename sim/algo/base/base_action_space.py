""" 策略的动作空间

泛型编程：每个算法都需要构建自己的动作数据类型，并在动作空间中，将高维动作转变成 VelCmd 指令
"""
from abc import ABC, abstractmethod
from queue import Queue
from typing import TypeVar, Generic, Optional

from sim.platform.sim_types import VelCmd

ActionT = TypeVar('ActionT')    # 策略的直接输出，应该和Prompt一致
class BaseActionSpace(ABC, Generic[ActionT]):
    """ 基础的策略输出

    用于保存 Policy 输出的 high-/low-level actions，将其转换成 VelCmds，依次保存起来，用于 AirSimPlatform 调用
    
    Attributes:

        actions:        按顺序保存策略的输出，遵循FIFO规则:     [action1, action2, action3,...]
        _vel_cmds:      按顺序保存速度指令输出，遵循FIFO规则:   [VelCmd1, VelCmd2, VelCmd3,...]
    
    """
    def __init__(self, ):
        self.actions: Optional[Queue[ActionT]] = None 
        self._vel_cmds: Queue[VelCmd]
        self.done: bool = False

    @abstractmethod
    def _save_actions(self, *args) -> None:
        """ 保存Policy的输出 """

    @abstractmethod
    def to_vel_cmd(self): 
        """ 将Policy的输出依次转变成 VelCmd """
