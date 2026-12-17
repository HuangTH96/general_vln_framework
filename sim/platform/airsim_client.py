import time

import airsim
import numpy as np

from sim.sim_types import VelCmd, Observation
from sim.platform.base_platform import BasePlatform

class AirSimClient(BasePlatform):
    """ airsim client
    
    提供以下功能 
    1. 连接
    2. 获取观测 -> RGB图像
    3. 起飞、降落、悬停
    4. 速度控制
    5. 更换出生点
    6. 结束
    """
    def __init__(self, config):
        self.ip = config['airsim_ip']
        self.port = config['airsim_port']
        self.vehicle_name = config['vehicle_name']
        self.camera_name = config['camera_name']
        self.takeoff_altitude = config['takeoff_altitude']
        self.client = None

    # ---------- 内部工具 ----------
    def _require_connected(self):
        if self.client is None:
            raise RuntimeError("AirSimClient 尚未连接，请先调用 connect()")

    @staticmethod
    def _flu2frd(cmd: VelCmd):
        """机体系 FLU -> AirSim 机体系 FRD（yaw 左转为正 -> 顺时针为正）。"""
        return cmd.vx, -cmd.vy, -cmd.vz, -cmd.yaw_rate

    # ---------- 连接 ----------
    def connect(self) -> None:
        """连接仿真器，取得 API 控制权并解锁电机。"""
        self.client = airsim.MultirotorClient(ip=self.ip, port=self.port)
        self.client.confirmConnection()  
        self.client.enableApiControl(True, vehicle_name=self.vehicle_name)
        self.client.armDisarm(True, vehicle_name=self.vehicle_name)

    # ---------- 观测 ----------
    def get_rgb(self):
        """返回 (H, W, 3) 的 RGB uint8 图像。"""
        self._require_connected()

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
        img_bgr = buf.reshape(r.height, r.width, 3)
        return img_bgr[:,:,::-1].copy()

    def get_observation(self) -> Observation:
        return Observation(rgb=self.get_rgb(), timestamp=time.time())
    
    # ---------- 事件级控制 ----------
    def takeoff(self):
        self._require_connected()
        self.client.takeoffAsync(vehicle_name=self.vehicle_name).join()

        # AirSim 的 NED 里"向上 h 米"对应 z = -h
        self.client.moveToZAsync(
            -self.takeoff_altitude, 1.0, vehicle_name=self.vehicle_name
        ).join()

    def land(self):
        self._require_connected()
        self.client.landAsync(vehicle_name=self.vehicle_name).join()

    def hover(self):
        self._require_connected()
        self.client.hoverAsync(vehicle_name=self.vehicle_name).join()

    # ---------- 速度控制 ----------
    def move_by_vel(self, command: VelCmd):
        """ 按机体系 FLU 速度飞行 cmd.duration_s 秒（阻塞）。"""
        self._require_connected()

        if self.frame == 'world_ned':
            self._move_by_vel_world(command)
        elif self.frame == 'body_ned':
            self._move_by_vel_body(command)
        else:
            raise TypeError(f"Only support world NED and body NED frames, but get {self.frame}\n")

    def _move_by_vel_body(self, command: VelCmd):
        
        vx_frd, vy_frd, vz_frd, yaw_rate_frd = self._flu2frd(command)

        print(f"[MOVEMENT] Executing move (body): vx={vx_frd:.2f} m/s, vy={vy_frd:.2f} m/s, "
              f"vz={vz_frd:.2f} m/s (DOWN+/UP-), yaw_rate={yaw_rate_frd:.1f}°/s, duration={command.duration_s:.2f}s")

        yaw_mode = airsim.YawMode(is_rate=True, yaw_or_rate=yaw_rate_frd)
        self.client.moveByVelocityBodyFrameAsync(
            vx_frd,
            vy_frd,
            vz_frd,
            command.duration_s,
            airsim.DrivetrainType.MaxDegreeOfFreedom,
            yaw_mode,
            vehicle_name=self.vehicle_name
        ).join()

    def _move_by_vel_world(self):
        pass

    # ---------- utils -----------
    def set_init_pos(self):
        """ 更换飞机出生点 
        
        调用 self.client.simSetVehiclePose() 函数实现
        """
        pass

    # ---------- 收尾 ----------
    def stop(self):
        if self.client is None:
            return

        try:
            self.client.hoverAsync(vehicle_name=self.vehicle_name).join()
            self.client.landAsync(vehicle_name=self.vehicle_name).join()
        finally:
            self.client.armDisarm(False)
            self.client.enableApiControl(False)
            print('[AirSimClient] Stopped as required!\n')