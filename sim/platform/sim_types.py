""" AirSimPlatform 支持的指令类型

VelCmd -> move_by_vel()
"""

from dataclasses import dataclass

@dataclass
class VelCmd:
    """机体系 FLU：前/左/上为正；yaw_rate 左转为正，deg/s。"""
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    yaw_rate: float = 0.0
    duration_s: float = 0.0
