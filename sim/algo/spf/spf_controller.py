
import math
from typing import List

from sim.algo.base.base_controller import BaseController
from sim.algo.spf.spf_types import SPFAction
from sim.platform.sim_types import VelCmd
class SPFController(BaseController):
    """ 将SPFAction转变成指令列表
    
    cmds是一个列表，有以下三种情况：
        1. 空列表：不运动。当需要根据目标距离缩放速度，却没有获得缩放后的移动距离时，返回空列表；或者预测的运动量太小，返回空列表。
        2. 先转向,再平移。cmds 中有两个元素，分别表示转向和平移。每个元素都是一个元组，每个元组有两个元素：字符串 和 VelCmd
        3. 只平移。当转动太小时，忽略转动。此时，cmds 只有一个元素，代表平移
    """
    def __init__(self, config):
        super().__init__(config)

        self.base_velocity = config.get('base_velocity', 1.0)
        self.base_yaw_rate = config.get('base_yaw_rate', 10.0)
        self.target_angle_thr = config.get("target_angle_thr", 10)
        self.min_command_duration = config.get("min_command_duration", 2.0)

    def to_cmds(self, action: SPFAction) -> List[VelCmd]:
        cmds = []

        # 根据和障碍物的距离，缩放运动速度
        if hasattr(action, "adaptive_depth") and action.adaptive_depth is not None:
            depth_factor = action.adaptive_depth

            if depth_factor == 0:
                print(
                    "[ADAPTIVE TIMING] Depth 0 detected - No movement commands will be generated"
                )
                return []
            else:
                velocity_multiplier = depth_factor
                print(
                    f"[ADAPTIVE TIMING] Using depth factor {depth_factor:.2f} for movement velocity"
                )
        else:
            # 无缩放
            velocity_multiplier = 1.0

        velocity_scale = self.base_velocity * velocity_multiplier
        base_yaw_rate = self.base_yaw_rate * velocity_multiplier

        total_distance = math.sqrt(action.dx**2 + action.dy**2 + action.dz**2)

        # 几乎不运动
        if total_distance < 0.01:
            print(f"运动距离过小: {total_distance}，忽略不计，无运动指令！\n")
            return []

        # Step 1: Calculate yaw angle needed to face the target
        distance_xy = math.sqrt(action.dx**2 + action.dy**2)
        if distance_xy > 0.01:
            # 计算向右偏转的度数
            target_angle = math.degrees(math.atan2(action.dx, action.dy))   

            # 归一化，向左/向右都只能180度
            if target_angle > 180:
                target_angle -= 360
            elif target_angle < -180:
                target_angle += 360

            print(
                f"[YAW DEBUG] dx={action.dx:.3f}, dy={action.dy:.3f}, target_angle={target_angle:.1f}°"
            )

            # Add rotation command if angle is significant
            if abs(target_angle) > self.target_angle_thr:
                # TODO: 将 target_angle 和 base_yaw_rate 转变成 VelCmd 中的 yaw_rate
                vel_cmd = VelCmd(
                    yaw_rate=base_yaw_rate,
                    duration_s=(target_angle/base_yaw_rate)
                )
                cmds.append(('rotate_yaw',vel_cmd))
                print(f"[YAW DEBUG] Adding rotation command: {target_angle:.1f}°")
            else:
                print(
                    f"[YAW DEBUG] Target angle {target_angle:.1f}° is within threshold, no yaw"
                )

        # Step 2: Move forward after rotation (or if no rotation needed)
        # Use full velocity for forward movement
        vx = velocity_scale
        vy = 0  # No sideways movement

        # Calculate vertical velocity to maintain correct angle
        if distance_xy > 0.01:
            vz = (-action.dz / distance_xy) * velocity_scale
            duration = max(distance_xy / velocity_scale, self.min_command_duration)
        else:
            vz = 0
            duration = self.min_command_duration

        print(
            f"[MOVEMENT DEBUG] action.dz={action.dz:.3f}, vx={vx:.2f}, vz={vz:.2f}, duration={duration:.2f}s"
        )

        move_cmd = VelCmd(
            vx=vx,
            vy=vy,
            vz=vz,
            yaw_rate=0.0,
            duration_s=duration
        )
        cmds.append(('move_veloicty_cmd', move_cmd))
        return cmds