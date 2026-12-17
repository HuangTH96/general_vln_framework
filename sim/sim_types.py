""" 公共数据结构 """

from dataclasses import dataclass, field
import numpy as np
from typing import Optional

@dataclass
class VelCmd:
    """机体系 FLU：前/左/上为正；yaw_rate 左转为正，deg/s。"""
    vx: float
    vy: float
    vz: float
    yaw_rate: float = 0.0
    duration_s: float = 1.0

@dataclass
class Observation:
    rgb: np.ndarray          # (H, W, 3) RGB uint8
    timestamp: float         # 秒
    # 后续按需加：depth, pose(位置+姿态，统一 ENU/FLU)

@dataclass
class PolicyOutput:
    cmd: Optional[VelCmd]       # None 表示本步不动
    done: bool = False       # 策略认为任务完成（STOP）
    info: dict = field(default_factory=dict)   # 模型原始输出、推理耗时等，只用于日志