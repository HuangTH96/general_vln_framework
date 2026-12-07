
import argparse
import os

import cv2

from spf_airsim.spf_airsim import SPFAction, SPFObservation, SPFAirSimPlatform
from spf_airsim.spf_policy import SPFPolicy
from spf_airsim.qwen_model import VLMModel
from spf_airsim.utils import load_config



config = load_config()
def run_episode(
        platform: SPFAirSimPlatform,
        policy: SPFPolicy,
        instruction: str,
        max_steps: int = 50,
        max_failures: int = 1,
):
    pass


def main ():
    ap = argparse.ArgumentParser()
    ap.add_argument("--instruction", default="fly forward 3m")
    ap.add_argument("--max_steps", type= int, default=5)
    ap.add_argument("--config_path", default="./config")
    args = ap.parse_args()

    vlm = VLMModel(args.vlm_config)
    platform = SPFAirSimPlatform(args.cfg)
    policy = SPFPolicy(vlm, args)
    