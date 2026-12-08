import math
from dataclasses import dataclass
from typing import List, Tuple
import json

import numpy as np

from spf.qwen_model import VLMModel

@dataclass
class SPFAction:
    """Represents a relative movement action in 3D space"""
    dx: float  # Relative movement in each direction
    dy: float
    dz: float
    action_type: str
    screen_x: float = 0.0  # 2D projected coordinates for visualization
    screen_y: float = 0.0
    yaw_only: bool = False  # Flag for yaw-only movement (when object is too close)

    def __str__(self):
        if self.yaw_only:
            return f"Action({self.action_type}): YAW ONLY - Object too close ({self.dx:.1f}, {self.dy:.1f}, {self.dz:.1f})"
        else:
            return f"Action({self.action_type}): Move({self.dx:.1f}, {self.dy:.1f}, {self.dz:.1f})"

class SPFPolicy():
    def __init__(self, img_width=960, img_height=720, cfg_path: str = 'config_policy.yaml'):
        self.rotate_time = 3400
        self.move_time = 500
        self.vlm = VLMModel(cfg_path)

        self.image_width = img_width
        self.image_height = img_height

        # 反投影的参数
        self.fov_horizontal = 108.0
        self.fov_vertical = 108.0

    def _build_prompt(self, instruction: str):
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

    def _normalize(self, pixel_x, pixel_y):
        u_norm = int((pixel_x/1000.0) * self.image_width)
        v_norm = int((pixel_y/1000.0) * self.image_height)
        return u_norm, v_norm
    
    def _extract_target(self, response: str):
            """ 从VLM的回复中提取目标像素，预测的深度以及动作说明 """    

            # response_txt = self.vlm._clean_response_text(response)
            print(f"得到VLM回复： {response}\n")
    
            points_data = json.loads(response)
            if not points_data:
                raise ValueError("No points returned from VLM")
    
            point_info = points_data[0]
    
            y, x = point_info['point']
            u_norm, v_norm = self._normalize(x, y)
    
            d_vlm = point_info.get('depth', 4)
            label = point_info.get('label', 'No Reason')
            return u_norm ,v_norm , d_vlm, label
        
    def _adapte_depth(self, d_vlm: float) -> float:
        """ 使用非线性scaling curve 对深度进行缩放
        
        靠近障碍物时运动更保守，开阔地带运动更激进；如果靠得太近，则只转向，无移动
        """
        if d_vlm <= 1:
            d_adj = 0.5
            yaw_only = True
            print(f'VLM估算得深度太小，只有{d_vlm}米。调整到0.5m，并且只转向，无移动\n')
            return d_adj, yaw_only
        else:
            # d_adj = (d_vlm/10.0)**2 * 8
            d_adj = d_vlm * 0.7
            yaw_only = False
            print(f"VLM估算得深度为：{d_vlm}，调整到{d_adj}\n")
            return d_adj, yaw_only

    def _project_to_3D(self, u_norm: float, v_norm: float, depth: float) -> SPFAction:
        """ 按照论文中的公式（3），将算法的输出（像素 + 距离）转换到TELLO坐标系中的相对位移。
                
        相机系: 按照Prompt中的规定
        TELLO: x=右, y=前, 上=z
            
        Args:
            u_norm, v_norm 目标像素在图像坐标系中，归一化过的坐标
            depth: 自适应过的目标深度信息
            label: 动作说明
        """
        reference_y = self.image_height * 0.35

        x_normalized = (u_norm - self.image_width/2) / (self.image_width/2)
        y_normalized = (reference_y - v_norm) / (self.image_height/2)

        # 基于垂直位置调整深度信息
        depth_factor = 1.0 + (y_normalized * 0.5)
        y_3d = depth * depth_factor

        # 计算3D坐标
        x_3d = depth * x_normalized * np.tan(np.radians(self.fov_horizontal/2))
        z_3d = depth * y_normalized * np.tan(np.radians(self.fov_vertical/2))

        return x_3d, y_3d, z_3d
    
    def reason(self, image: np.ndarray, instruction: str) -> SPFAction:
        prompt = self._build_prompt(instruction)
        response: str = self.vlm.generate_response(prompt=prompt, image_rgb=image)

        u, v, d_vlm, action_description = self._extract_target(response)

        # 缩放depth
        d_adj, yaw_only = self._adapte_depth(d_vlm)

        # 投影到FLU坐标系中    
        x_3d, y_3d, z_3d = self._project_to_3D(u,v,d_adj)
        
        return SPFAction(
            dx=x_3d,
            dy=y_3d,
            dz=z_3d,
            action_type='move',
            screen_x=u,
            screen_y=v,
            yaw_only=yaw_only
        )

    def action_to_commands(self, action: SPFAction) -> List[Tuple[str, int]]:
        """ 将相对运动变成具体的动作指令 
        
        也就是tello_platform._execute_tello_action 中的action
        """
        commands = []

        # Check if this is a yaw-only action (object too close)
        if hasattr(action, 'yaw_only') and action.yaw_only:
            print("[SAFETY] Object too close - YAW ONLY mode activated")

            # Only generate yaw commands, no forward/backward or up/down movement
            target_angle = math.degrees(math.atan2(action.dx, action.dy)) % 360

            if abs(action.dx) > 0.01 or abs(action.dy) > 0.01:
                if target_angle > 180:
                    yaw_duration = int(abs(360 - target_angle) * (self.rotate_time/360))
                    commands.append(('yaw_left', yaw_duration))
                    print(f"[YAW ONLY] Yaw left {abs(360 - target_angle):.1f}° ({yaw_duration}ms)")
                else:
                    yaw_duration = int(target_angle * (self.rotate_time/360))
                    commands.append(('yaw_right', yaw_duration))
                    print(f"[YAW ONLY] Yaw right {target_angle:.1f}° ({yaw_duration}ms)")
            else:
                print("[YAW ONLY] No significant horizontal movement, no yaw needed")

            # Skip pitch_forward, increase_throttle, decrease_throttle commands
            print("[YAW ONLY] Skipping forward/backward and up/down movements for safety")
            return commands

        # Normal operation - generate all movement commands
        # 1. Calculate yaw angle needed
        target_angle = math.degrees(math.atan2(action.dx, action.dy)) % 360

        # 2. Add yaw command if needed (if there's horizontal movement)
        if abs(action.dx) > 0.01 or abs(action.dy) > 0.01:
            if target_angle > 180:
                commands.append(('yaw_left', int(abs(360 - target_angle) * (self.rotate_time/360))))
            else:
                commands.append(('yaw_right', int(target_angle * (self.rotate_time/360))))

        # 3. Add forward movement if needed
        distance_xy = math.sqrt(action.dx**2 + action.dy**2)
        if distance_xy > 0.01:
            commands.append(('pitch_forward', int(distance_xy * self.move_time)))

        # 4. Add vertical movement if needed
        if abs(action.dz) > 0.01:
            if action.dz > 0:
                commands.append(('increase_throttle', int(abs(action.dz) * self.move_time)))
            else:
                commands.append(('decrease_throttle', int(abs(action.dz) * self.move_time)))

        return commands