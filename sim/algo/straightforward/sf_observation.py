from dataclasses import dataclass
import numpy as np

@dataclass
class SFObservation:
    rgb: np.ndarray       # (H, W, 3) RGB uint8
    timestamp: float      # 取图时刻，秒