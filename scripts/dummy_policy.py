from sim.platform.airsim_client import AirSimClient
from sim.algo.dummy_policy import DummyPolicy
from sim.runner import run_episode

cfg = dict(airsim_ip="127.0.0.1", airsim_port=41451,
           vehicle_name="Drone1", camera_name="front_center",
           takeoff_altitude=3.0, max_speed=2.0)

platform = AirSimClient(cfg)
platform.connect()
print(run_episode(platform, DummyPolicy(), "fly forward", "outputs/smoke"))