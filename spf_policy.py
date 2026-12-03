
import math
from dataclasses import dataclass
from typing import Optional
import json
import time

import numpy as np
import cv2

from airsim_platform import CameraIntrinsics
from spf_airsim import SPFAirSimPlatform
from spf_airsim import SPFAction, SPFObservation
from utils import load_config
from qwen_model import VLMModel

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
    u: float                    # 目标像素在图像中的水平位置
    v: float                    # 目标像素在图像中的垂直位置
    dx: float                   # 机体系 前 为正，米
    dy: float                   # 机体系 左 为正，米
    dz: float                   # 机体系 上 为正，米
    dyaw: float = 0.0           # 偏航增量，弧度，逆时针（左转）为正
    action_description = ""     # 动作说明

# ----------------------------------------------------------------------
# 策略
# ----------------------------------------------------------------------
class SPFPolicy:
    def __init__(
        self,
        cfg_path: str
    ):
        self.vlm = VLMModel(cfg_path=cfg_path)
        self.cfg = load_config(cfg_path=cfg_path)
        self.adaptive_mode = self.cfg.get('adaptive_mode', True)
        self.d_min = self.cfg.get('d_min', 2.0)
        self.camera_intrinsics = CameraIntrinsics()
        self.airsim_platform = SPFAirSimPlatform(cfg_path=cfg_path)
        self._log_decision = self.cfg.get('log_decision', True)

        if self._log_decision:
            self._log_save_dir = self.cfg.get('log_save_dir')

        # adaptive params
        if self.adaptive_mode:
            self.s: float = 10.0             # 全局缩放系数
            self.L: float = 10.0             # 距离标签上限
            self.d_min: float = 0.1          # 最小步长, 米
            self.p: float = 1.8              # 曲线非线性程度

    def build_prompt(self, instruction: str):
        prompt = f""" 
        You are a drone navigation expert analyzing a drone camera view.

        Task: {instruction}

        First, identify ALL objects in the image that match the description "{instruction}".
        Then, select the MOST RELEVANT target object and place a single point DIRECTLY ON that object.

        Return in this exact JSON format:
        [{{"point": [y, x], "depth": depth_value, "label": "action description"}}]

        Coordinate system:
        - x: 0-1000 scale (500=center, >500=right, <500=left)
        - y: 0-1000 scale (lower values=higher in image/sky)
        - depth: 1-10 scale where:
            * 1: Object is very close/large in frame"%Y%m%d_%H%M%S"
            * 10: Object is far away/small in frame

        IMPORTANT:
        - Place the point PRECISELY on the center of the target object
        - Choose the largest/closest matching object if multiple exist
        - Assess the depth based on how much of the frame the object occupies
        - Your accuracy in point placement is critical for navigation success
        """

        return prompt
    
    def _extract_target(self, response: str):
        """ 从VLM的回复中提取目标像素，预测的深度以及动作说明 """    
        response_txt = self.vlm._clean_response_text(response)
        print(f"得到VLM回复： {response_txt}\n")

        points_data = json.loads(response_txt)
        if not points_data:
            raise ValueError("No points returned from VLM")

        point_info = points_data[0]

        y, x = point_info['point']
        u = int((x/1000.0) * self.image_width)
        v = int((y/1000.0) * self.image_height)

        d_vlm = point_info.get('depth', 4)
        label = point_info.get('label', 'No Reason')
        return u,v,d_vlm,label
    
    def _adapte_depth(self, d_vlm: float) -> float:
        """d_VLM -> 实际前向步长 d_adj (米)。"""
        
        return max(self.d_min, self.s * (max(d_vlm, 0.0) / self.L) ** self.p)

    def _project_to_bodymove(self, u: float, v: float, depth: float, label: str) -> SPFAction:
        """ 根据单孔相机模型，将算法的输出（像素 + 距离）转换到机体系 FLU 中的位移。
        
        假设相机朝前、无俯仰/横滚(settings.json 里 Pitch=0)。
        
        相机系: 按照Prompt中的规定
        FLU: 前=z, 左=-x, 上=-y
            
        Args:
            u, v 目标像素在图像坐标系中的坐标
            depth: vlm预测的目标深度信息，或者是自适应过的目标深度信息
            K: AirSim 的 settings.json 文件中规定的相机参数
        """
        x_right = (u - self.camera_intrinsics.cx) / self.camera_intrinsics.fx * depth
        y_down = (v - self.camera_intrinsics.cy) / self.camera_intrinsics.fy * depth
        
        yaw = math.degrees(math.atan2(x_right, y_down))
        if abs(yaw) < 10:
            Warning(f"计算得到的偏航角度非常小：{yaw}")

        return SPFAction(
            u=u,
            v=v,
            dx=depth,
            dy=-x_right,
            dz=-y_down,
            dyaw=yaw,
            action_description=label
        )

    def _log_decision(self, image, action: SPFAction):
        timestamp = time.strftime("%Y%m%d_%H%M%S")
        viz_image = image.copy()

        cv2.circle(
            viz_image,
            int(action.u),
            int(action.v),
            10,
            (0,255,0),
            -1)

        cv2.putText(
            viz_image,
            f"目标机体运动量：{action.dx:.1f}, {action.dy:.1f}, {action.dz:.1f}",
            (int(action.u) + 15, int(action.v)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (255, 255, 255),
            2,
        )

        save_path = f"{self._log_save_dir}/decision_{timestamp}.jpg"
        cv2.imwrite(save_path, viz_image)

    def reason(self, obs: SPFObservation, instruction: str) -> SPFAction:
        response: str = self.vlm.generate_response(obs.rgb, instruction)

        action: SPFAction = self._extract_target(response)

        if self.log_decision:
            self._log_decision(obs.rgb, action)

        if self.adaptive_mode:
            depth = self._adapte_depth(action.d_vlm)
        else:
            depth = action.d_vlm

        return self._project_to_bodymove(action.u,action.v,depth,action.label)
        