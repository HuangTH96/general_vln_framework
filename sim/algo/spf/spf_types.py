from dataclasses import dataclass
from typing import Optional

import numpy as np

@dataclass
class SPFObservation:
    rgb: np.ndarray 
    timestamp: float

@dataclass
class SPFAction:
    dx: float                                   # 目标点的相对位移，向右为正方向
    dy: float                                   # 目标点的相对位移，向前为正方向
    dz: float                                   # 目标点的相对位移，向上为正方向
    action_type: str
    screen_x: float = 0.0                       # 2D projected coordinates for visualization
    screen_y: float = 0.0
    detected_obstacles: Optional[list] = None   # Store detected obstacles (obstacle_mode only)
    yaw_only: bool = False                      # Flag for yaw-only movement (when object is too close

    def __str__(self):
        if self.yaw_only:
            return f"Action({self.action_type}): YAW ONLY - Object too close ({self.dx:.1f}, {self.dy:.1f}, {self.dz:.1f})"
        else:
            return f"Action({self.action_type}): Move({self.dx:.1f}, {self.dy:.1f}, {self.dz:.1f})"
