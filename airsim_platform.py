"""
airsim_platform.py 
==================
AirSimPlatform：

1. 把 AirSim 的 API 封装成通用的平台接口: connect、reset、close、takeoff、land、hover
2. 提供辅助工具: get_rgb、 get_intrinsics、mark_collision_baseline、has_collided、check_connect、get_pose_enu、 get_pose_ned、wrap_pi
3. 坐标系转换(ENU/FLU <-> NED/FRU）: _convert_enu_ned_pos_vel、_convert_enu_ned_abs_yaw, convert_enu_ned, convert_flu_frd

----------------------------------------------
*ROS/机器人领域的坐标系约定*
----------------------------------------------

世界系 (ENU)：x=东, y=北, z=上；原点 = AirSim 里飞机的出生点
机体系 (FLU)：x=前, y=左, z=上
偏航角 yaw ：ENU 约定，弧度，逆时针为正，0 = 朝东，pi/2 = 朝北
单位       ：位置/位移 米，速度 米/秒，角度 弧度（只有调 AirSim 接口时才转成度）

*AirSim* 

世界系（NED）：x=北, y=东, z=下
机体系（FRD）：x=前, y=右, z=下）
偏航角 yaw  ： 顺时针为正、0 = 朝北。

*转换关系*
位置   ENU = [y_ned, x_ned, -z_ned]
yaw    yaw_enu = pi/2 - yaw_ned
机体系 FLU = [x_frd, -y_frd, -z_frd]
"""

from __future__ import annotations

import math
import time 
from dataclasses import dataclass
from abc import ABC, abstractmethod
from typing import Generic, TypeVar, Optional

from utils import load_config

import numpy as np

import airsim

ObsT = TypeVar("ObsT")      # 观测类型，由子类决定
ActT = TypeVar("ActT")      # 动作类型，由子类决定
# ----------------------------------------------------------------------
# 数据类型：这是"平台 <-> 算法"的契约，以后可以单独挪到 api/ 目录
# ----------------------------------------------------------------------
@dataclass
class CameraIntrinsics:
    """针孔相机内参，SPF 把图上的 2D 点反投影成 3D 方向时要用。"""
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

@dataclass
class ExecResult:
    """一次动作执行的结果，算法据此决定是否继续。"""
    success: bool              # 动作是否正常执行完
    collided: bool             # 执行过程中是否发生了新的碰撞
    message: str = ""

# --------------- utils ------------
def wrap_pi(a: float) -> float:
    """把角度规整到 [-pi, pi]。"""
    return (a + math.pi) % (2 * math.pi) - math.pi

def _convert_enu_ned_pos_vel(x: float, y: float, z: float) -> np.ndarray:
    """ENU <-> NED 互转,只用于位置/速度。"""
    return np.array([y, x, -z])

def _convert_enu_ned_abs_yaw(yaw: float) -> float:
    """ENU <-> NED 互转,只用于"绝对"偏航角。偏航"增量"不能用它,直接取反。"""
    return wrap_pi(math.pi / 2 - yaw)

def convert_enu_ned(x: float, y: float, z: float, yaw: float):
    """ENU <-> NED 互转,一次转换 位置/速度 + 绝对 yaw。"""
    return _convert_enu_ned_pos_vel(x, y, z), _convert_enu_ned_abs_yaw(yaw)

def convert_flu_frd(x: float, y: float, z: float) -> np.ndarray:
    """机体系 FLU <-> FRD 互转(前不变,左右、上下取反)。"""
    return np.array([x, -y, -z])

# --------------- 平台基类 -----------------    
class AirSimPlatform(ABC, Generic[ObsT, ActT]):
    def __init__(
        self,
        cfg_path: str = 'airsim_config'
    ):  
        config = load_config(cfg_path)
        self.ip = config['airsim_ip']
        self.port = config['airsim_port']
        self.vehicle_name = config['vehicle_name']
        self.camera_name = config['camera_name']
        self.takeoff_altitude = config['takeoff_altitude']

        self.client: Optional[airsim.MultirotorClient] = None
        self._intrinsics: Optional[CameraIntrinsics] = None        # 内参只算一次，缓存
        self._collision_stamp = 0                               # 记录"已知的最近一次碰撞时间戳"，用来识别"新碰撞"

        # TODO: 创建实例时，自动 connect
    @abstractmethod
    def get_observation(self) -> ObsT: 
        """ 组装算法所需的观测 """

    @abstractmethod
    def execute(self, action: ActT) -> ExecResult:
        """ 执行算法输出的高维语义动作， 阻塞到完成 """
    
    # ----------------- 连接 / 生命周期 -----------------
    def connect(self) -> None:
        """连接仿真器，取得 API 控制权并解锁电机。"""
        self.client = airsim.MultirotorClient(ip=self.ip, port=self.port)
        self.client.confirmConnection()  
        self.client.enableApiControl(True, vehicle_name=self.vehicle_name)
        self.client.armDisarm(True, vehicle_name=self.vehicle_name)

        # 从airsim中估算相机内参
        # self._intrinsics = None
        self._estimated_intrinsics()

        self._collision_stamp = self.client.simGetCollisionInfo(
            vehicle_name=self.vehicle_name
        ).time_stamp

    def reset(self) -> None:
        """重置仿真（飞机回到出生点）。
        
        reset 之后 API 控制权和解锁状态会丢，所以要重新 connect。
        """
        assert self.client is not None, "请先 connect()"

        self.client.reset()
        time.sleep(0.5)  # 给仿真器一点时间稳定

        # self.client.reset() 后，强制要求
        self.client.enableApiControl(True, vehicle_name=self.vehicle_name)
        self.client.armDisarm(True, vehicle_name=self.vehicle_name)

    def close(self) -> None:
        """ 释放控制权。"""

        if self.client is None:
            return
        
        self.client.armDisarm(False, vehicle_name=self.vehicle_name)
        self.client.enableApiControl(False, vehicle_name=self.vehicle_name)
        self.client = None

    # ----------------- 基础动作：起飞 / 降落 / 悬停 -----------------
    def takeoff(self) -> None:
        """起飞并爬升到 takeoff_altitude。
        
        .join() 表示阻塞到动作完成。
        """
        self.check_connect()

        # 直接起飞到3米
        self.client.takeoffAsync(vehicle_name=self.vehicle_name).join()
        
        # 然后再移动到目标高度
        # AirSim 的 NED 里"向上 h 米"对应 z = -h
        self.client.moveToZAsync(
            -self.takeoff_altitude, 1.0, vehicle_name=self.vehicle_name
        ).join()

    def land(self) -> None:
        self.check_connect()
        self.client.landAsync(vehicle_name=self.vehicle_name).join()

    def hover(self) -> None:
        self.check_connect()
        self.client.hoverAsync(vehicle_name=self.vehicle_name).join()

    # ----------------- utils -----------------
    def get_rgb(self) -> np.ndarray:
        """取一帧 RGB 图
        
        Returns:
            (H, W, 3) uint8 的3维张量
        
        """
        # ImageRequest(相机名, 图像类型, 是否浮点像素, 是否压缩)
        # 这里要原始 uint8 像素，所以后两个都是 False
        responses = self.client.simGetImages(
            [airsim.ImageRequest(self.camera_name, airsim.ImageType.Scene, False, False)],
            vehicle_name=self.vehicle_name,
        )

        if not responses or responses[0].width == 0:
            raise RuntimeError(
                f"取图失败：请检查相机名 '{self.camera_name}' 是否存在于 settings.json"
            )
        
        r = responses[0]
        buf = np.frombuffer(r.image_data_uint8, dtype=np.uint8)

        channels = buf.size // (r.height * r.width)  # 有的版本是 3 通道，有的是 4 通道
        img = buf.reshape(r.height, r.width, channels)[:, :, :3]
        # AirSim 返回的是 BGR 顺序，转成 RGB
        return img[:, :, ::-1].copy()

    def _estimated_intrinsics(self, width: int, height: int):
            """ 估算相机的内参
            
            Returns：
                包括rgb图像的宽度和高度，相机焦距fx fy，以及主点的横坐标cx cy
            """
    
            if self._intrinsics is None or (self._intrinsics.width, self._intrinsics.height) != (width, height):
                info = self.client.simGetCameraInfo(self.camera_name, vehicle_name=self.vehicle_name)
                
                fov = math.radians(info.fov)                  # AirSim 给的是水平 FOV（度）
                fx = (width / 2.0) / math.tan(fov / 2.0)
                
                self._intrinsics = CameraIntrinsics(
                    width=width, height=height, fx=fx, fy=fx, cx=width / 2.0, cy=height / 2.0
                )

    def get_pose_enu(self):
        """ 读取飞机姿态，并转换到世界坐标系中
        
        AirSim中的世界坐标系采用NED坐标，需要转换成 ENU
        """
        kin = self.client.getMultirotorState(vehicle_name=self.vehicle_name).kinematics_estimated

        p, v = kin.position, kin.linear_velocity
        _, _, yaw_ned = airsim.to_eularian_angles(kin.orientation)  # 返回 (pitch, roll, yaw)
                
        position, yaw_enu = convert_enu_ned(p.x_val, p.y_val, p.z_val, yaw_ned)
        velocity: np.ndarray = convert_enu_ned(v.y_val, v.x_val, -v.z_val)

        yaw = wrap_pi(yaw_enu)
        return position, yaw, velocity

    def get_pose_ned(self):
        """ 读取飞机姿态，无坐标系变化
        
        内部用：直接返回 NED 位置 (n, e, d) 和 NED yaw，避免来回转换出错。
        """
        kin = self.client.getMultirotorState(vehicle_name=self.vehicle_name).kinematics_estimated
        p = kin.position
        _, _, yaw_ned = airsim.to_eularian_angles(kin.orientation)
        return (p.x_val, p.y_val, p.z_val), yaw_ned

    # def mark_collision(self) -> None:
    #     """记下当前碰撞时间戳,之后只关心"新的"碰撞。"""
    #     self._collision_stamp = self.client.simGetCollisionInfo(
    #         vehicle_name=self.vehicle_name
    #     ).time_stamp

    # def has_collided(self) -> bool:
    #     """ 判断是否有新的碰撞
        
    #     AirSim 的 has_collided 在碰撞后会一直为 True，所以需要用时间戳判断自上次记录之后有没有新的碰撞。
    #     """
    #     info = self.client.simGetCollisionInfo(vehicle_name=self.vehicle_name)
    #     return bool(info.has_collided and info.time_stamp != self._collision_stamp)

    # TODO： 将mark_collision 和 has_collied 合并
    def check_collision(self):
        """ 判断碰撞
        
        """
        info = self.client.simGetCollisionInfo(vehicle_name=self.vehicle_name)

        if not info.has_collided:
            return False
        elif info.has_collided:
            self._collision_stamp = info.time_stamp
            return True
        else:
            raise ValueError("No valid collision info!\n")

    def check_connect(self) -> None:
        if self.client is None:
            raise RuntimeError("AirSimPlatform 还没有 connect()")


