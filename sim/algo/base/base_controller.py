from abc import ABC, abstractmethod
from typing import TypeVar, Generic

from sim.platform.airsim_platform import AirSimPlatform

ActionT = TypeVar('ActionT')
CmdT = TypeVar('CmdT')
class BaseController(ABC, Generic[ActionT, CmdT]):
    def __init__(self, config: dict):
        self.platform: AirSimPlatform = AirSimPlatform(config)

    @abstractmethod
    def to_cmd(self, action: ActionT) -> CmdT:
        """ 将高位动作转换成执行指令 """

