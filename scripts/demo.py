from sim.platform.airsim_platform import AirSimPlatform
from sim.algo.straightforward.straight_forward import StraightForward
from sim.algo.straightforward.runner import run_episode

cfg = dict(airsim_ip="127.0.0.1", airsim_port=41451,
           vehicle_name="BaseDrone", camera_name="front_camera",
           takeoff_altitude=3.0,
           sim_step = 5)

platform = AirSimPlatform(cfg)
platform.connect()
print(run_episode(platform, StraightForward(n_steps=cfg["sim_step"]), "fly forward", "outputs/smoke", cfg["sim_step"]))