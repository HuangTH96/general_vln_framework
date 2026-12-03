from dataclasses import dataclass
import time
import math
from typing import Optional

import airsim
import numpy as np

from airsim_platform import AirSimPlatform, CameraIntrinsics, ExecResult, wrap_pi, convert_enu_ned



@dataclass
class SPFObservation:
    """ SPF 一步预测需要的所有观测信息 """
    rgb: np.ndarray                 # (H, W, 3) uint8,RGB 顺序
    timestamp: float
    intrinsics: CameraIntrinsics    
    position: np.ndarray            # (3,) ENU,米    
    yaw: float                      # ENU 偏航,弧度
    vel: np.ndarray                 # (3,) ENU,米/秒
    collided: bool

@dataclass
class SPFAction:
    """ SPF 的动作: 机体系 FLU 下的相对位移 + 偏航增量 """
    dx: float                   # 机体系 前 为正，米
    dy: float                   # 机体系 左 为正，米
    dz: float                   # 机体系 上 为正，米
    dyaw: float = 0.0           # 偏航增量，弧度，逆时针（左转）为正
    speed: Optional[float]

# @dataclass
# class SPFExecResult(ExecResult):
#     final_position: Optional[np.ndarray]     # 必须带默认值，因为dataclass不允许 由默认值的字段后面接没有默认值的字段;在ExecResult中有一个message = ''

class SPFAirSimPlatform(AirSimPlatform[SPFObservation, SPFAction]):
    def __init__(self, cfg_path = 'airsim_config'):
        super().__init__(cfg_path)
        self.default_speed = self.cfg['default_speed']
        self.max_step_dist = self.cfg['max_step_dist'] 

    def get_observation(self) -> SPFObservation:
        """ 获取SPF所需的观测信息
        
        SPF 每一步调用一次：返回图像 + 内参 + 位姿 + 碰撞标志。
        
        Returns:
            Observation 包含RGB图像，时间戳，相机内参，飞机位置、偏航角和速度，以及是否发生碰撞
        """
        self.check_connect()
        
        rgb = self.get_rgb()
        t = time.time()
        position, yaw, velocity = self.get_pose_enu()

        return SPFObservation(
            rgb=rgb,
            timestamp=t,
            intrinsics=self.get_intrinsics(rgb.shape[1], rgb.shape[0]),
            position=position,
            yaw=yaw,
            vel=velocity,
            collided=self.has_collided(),
        )

    def execute(
        self,
        action: SPFAction
    ) -> ExecResult:
        """ 运动一段距离
        
        先原地转 dyaw，再按转完之后的机头方向飞 (dx, dy, dz)。阻塞到完成才返回。
                
        Args:
            SPFAction 自定义的高维动作，包含FLU机体坐标系下的相对位移和偏航增量，以及运动速度
        
        Returns:
            ExecResult
        """
        self._check_connect()

        dx, dy, dz, dyaw = action.dx, action.dy, action.dz, action.dyaw
        speed = action.speed or self.default_speed

        # 1) 安全限幅：位移太长就等比缩短
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        if dist > self.max_step_dist:
            k = self.max_step_dist / dist
            dx, dy, dz, dist = dx * k, dy * k, dz * k, self.max_step_dist

        self._collision_stamp = self.mark_collision_baseline()        # 记下当前碰撞基准，只关心"这一步里"的新碰撞

        # 2) 先转向。ENU 逆时针为正 -> NED 顺时针为正，所以符号取反
        (_, _, _), yaw_ned = self.get_pose_ned()
        new_yaw_ned = wrap_pi(yaw_ned) - dyaw    # dyaw 是ENU坐标系中的，yaw_ned 是NED坐标系中的

        self.client.rotateToYawAsync(
            math.degrees(new_yaw_ned), vehicle_name=self.vehicle_name  # AirSim 这里要"度"
        ).join()

        # 3) 再平移。位移很小就跳过，避免无意义的指令
        if dist > 1e-3:
            (n, e, d), _ = self.get_pose_ned()  # 转完后重新读位置，避免原地转向带来的漂移
            # FLU -> FRD：右 = -左，下 = -上
            fwd, right, down, _ = convert_enu_ned(dx, dy, dz)
            
            # 机体系FLU位移 -> NED 世界系位移（只用 yaw 旋转，忽略俯仰/横滚）
            tn = n + fwd * math.cos(new_yaw_ned) - right * math.sin(new_yaw_ned)
            te = e + fwd * math.sin(new_yaw_ned) + right * math.cos(new_yaw_ned)
            td = d + down

            self.client.moveToPositionAsync(
                tn, te, td, speed,
                timeout_sec=dist / speed + 1.0,  # 超时保护：理论时间 + 1 秒余量
                drivetrain=airsim.DrivetrainType.MaxDegreeOfFreedom,
                yaw_mode=airsim.YawMode(False, math.degrees(new_yaw_ned)),  # False=固定朝向，不是角速度
                vehicle_name=self.vehicle_name,
            ).join()

        # 4) 到位后悬停，等下一次观测
        self.client.hoverAsync(vehicle_name=self.vehicle_name).join()

        collided = self.has_collided()
        return ExecResult(
            success=not collided,
            collided=collided,
            message="collision" if collided else "no collision",
        )