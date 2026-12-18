from dataclasses import dataclass
from sim.algo.base.base_action_adapter import BaseActionAdapter
from sim.platform.sim_types import VelCmd

@dataclass
class SFAction:
    vx: float
    vy: float = 0.0
    vz: float = 0.0
    yaw_rate: float = 0.0
    duration_s: float = 1.0
    done: bool = False

class SFAdapter(BaseActionAdapter):
    def __init__(self): 
        super().__init__()

    def to_vel_cmd(self, action: SFAction):
        return VelCmd(
            vx=action.vx,
            vy=action.vy,
            vz=action.vz,
            yaw_rate=action.yaw_rate,
            duration_s=action.duration_s
        )       