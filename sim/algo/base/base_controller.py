from abc import ABC, abstractmethod
from typing import TypeVar, Generic, List

from sim.platform.base_platform import BasePlatform

ActionT = TypeVar('ActionT')
CmdT = TypeVar('CmdT')
class BaseController(ABC, Generic[ActionT, CmdT]):
    def __init__(self, platform: BasePlatform):
        self.platform = platform
        
    @abstractmethod
    def to_cmds(self, action: ActionT) -> List[CmdT]:
        """ 将高位动作转换成执行指令 """

