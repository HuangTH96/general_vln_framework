


from sim.algo.base.base_policy import BasePolicy
from sim.algo.spf.spf_types import SPFAction, SPFObservation
from sim.algo.spf.model import QwenModel

class SPFPolicy(BasePolicy):
    def __init__(self):
        super().__init__()
        self.qwen_model = QwenModel()

    def get_action(self, obs: SPFObservation) -> SPFAction:
        pass