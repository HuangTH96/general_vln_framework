from dataclasses import dataclass

import numpy as np

@dataclass
class SPFObservation:
    rgb: np.ndarray 
    timestamp: float

@dataclass
class SPFAction:
    pass