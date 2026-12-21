import yaml
import time

from sim.platform.airsim_platform import AirSimPlatform
from sim.algo.spf.spf_controller import SPFController
from sim.algo.spf.spf_policy import SPFPolicy
from sim.algo.spf.spf_types import *

def get_obs(platform: AirSimPlatform) -> SPFObservation:
        return SPFObservation(
            rgb=platform.get_rgb(),
            timestamp=time.time()
        )

def main():
    with open('sim/algo/spf/config.yaml', 'r') as f:
        config = yaml.safe_load(f)

    platform = AirSimPlatform(config=config)
    controller = SPFController(config=config)
    policy = SPFPolicy(config=config)

    platform.connect()
    platform.takeoff()

    current_command = input(
                "\nEnter high-level command (e.g., 'navigate through the center of the crane structure'): "
            )
    policy.reset(current_command)
    print("Starting in 3 seconds...")
    time.sleep(3)

    print("\nStarting control loop...")
    print("Press Ctrl+C to exit")

    try:
        while True:
            obs: SPFObservation = get_obs(platform)
            action: SPFAction = policy.get_action(obs)
            print(f"预测的运动为： ",
                f"dx = {action.dx}\ndy = {action.dy}\ndz = {action.dz}\n")

            cmds = controller.to_cmds(action=action)

            for cmd in cmds:
                cmd_type, value = cmd
                print(f"执行动作{cmd_type}\n")
                platform.move_by_vel(value)

            time.sleep(config.get('command_loop_delay', 2.0))
    except KeyboardInterrupt:
        print("\nInterrupt by user!")
    finally:
        platform.stop()

    return 0

if __name__ == '__main__':
    main()


