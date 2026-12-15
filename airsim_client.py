from dataclasses import dataclass

import airsim
from airsim import YawMode
import numpy as np

@dataclass
class VelCmd:
    """
    
    Attribute:
        frame 要么是 world_ned， 要么是 body_ned
    """
    frame: str
    vx: float
    vy: float
    vz: float
    duration_s: float

class AirSimClient:
    """
    
    只提供 
    1. 连接
    2. 获取观测
    3. 起飞、降落、悬停
    4. 速度控制
    """
    def __init__(self, config):
        self.ip = config['airsim_ip']
        self.port = config['airsim_port']
        self.vehicle_name = config['vehicle_name']
        self.camera_name = config['camera_name']
        self.takeoff_altitude = config['takeoff_altitude']

        self.yaw_mode = config.get('yaw_mode', True)
        if self.yaw_mode:
            self.yaw_rate = config.get('yaw_rate', 1.0)
        else:
            self.yaw_rate = 0.0

    def connect(self) -> None:
        """连接仿真器，取得 API 控制权并解锁电机。"""
        self.client = airsim.MultirotorClient(ip=self.ip, port=self.port)
        self.client.confirmConnection()  
        self.client.enableApiControl(True, vehicle_name=self.vehicle_name)
        self.client.armDisarm(True, vehicle_name=self.vehicle_name)

    def get_rgb(self):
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

    def takeoff(self):
        self.client.takeoffAsync().join

        # AirSim 的 NED 里"向上 h 米"对应 z = -h
        self.client.moveToZAsync(
            -self.takeoff_altitude, 1.0, vehicle_name=self.vehicle_name
        ).join()

    def land(self):
        self.client.landAsync(vehicle_name=self.vehicle_name).join()

    def hover(self):
        self.client.hoverAsync(vehicle_name=self.vehicle_name).join()

    def _move_by_vel(self, command: VelCmd):
        if command.frame == 'world_ned':
            self.move_by_global_vel(command)
        elif command.frame == 'body_ned':
            self.move_by_body_vel(command)
        else:
            raise TypeError(f"Only support world NED and body NED frames, but get {command.frame}\n")

    def move_by_vel_body(self, command: VelCmd):
        vx,vy,vz,duration= command.vx, command.vy, command.vz, command.duration_s

        print(f"[MOVEMENT] Executing move (body): vx={vx:.2f} m/s, vy={vy:.2f} m/s, vz={vz:.2f} m/s (DOWN+/UP-), yaw_rate={self.yaw_rate:.1f}°/s, duration={duration:.2f}s")

        # 按照 self.yaw_rate 角速率旋转，而非旋转指定角度
        yaw_mode = airsim.YawMode(is_rate=True, yaw_or_rate=self.yaw_rate)

        self.client.moveByVelocityBodyFrameAsync(
            vx,
            vy,
            vz,
            duration,
            airsim.DrivetrainType.MaxDegreeOfFreedom,
            yaw_mode
        ).join()

    def move_by_vel_world(self):
        pass

    def stop(self):
        self.client.hoverAsync().join()
        self.client.landAsync().join()
        self.client.armDisarm(False)
        self.client.enableApiControl(False)
        print('[AirSimClient INFO] AirSim Client is stopped as required!\n')