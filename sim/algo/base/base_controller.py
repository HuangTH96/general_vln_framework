from abc import ABC, abstractmethod
from typing import TypeVar, Generic

from sim.platform.base_platform import BasePlatform

ActionT = TypeVar('ActionT')
CmdT = TypeVar('CmdT')
class BaseController(ABC, Generic[ActionT, CmdT]):
    def __init__(self, platform: BasePlatform):
        self.platform = platform
        
    @abstractmethod
    def to_cmd(self, action: ActionT) -> CmdT:
        """ 将高位动作转换成执行指令 """

