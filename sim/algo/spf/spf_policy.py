

from sim.algo.base.base_controller import BaseController
from sim.algo.base.base_policy import BasePolicy
from sim.algo.spf.spf_types import SPFAction, SPFObservation

class SPFPolicy(BasePolicy):
    def __init__(self):
        super().__init__()
        self.qwen_model = None


    def get_action(self, obs: SPFObservation) -> SPFAction:
        pass