import json
from typing import Tuple

import numpy as np

from sim.algo.base.base_policy import BasePolicy
from sim.algo.spf.spf_types import SPFAction, SPFObservation
from sim.algo.spf.model import QwenModel

class SPFPolicy(BasePolicy):
    def __init__(self, config):
        super().__init__()
        self.qwen_model = QwenModel()
        self.image_width = config.get("image_width", 480)
        self.image_height = config.get("image_height", 960)
        self.adaptive_mode = config.get('adaptive_mode', False)
        self.fov_horizontal = config.get('fov_horizontal', 69)

    def get_action(self, obs: SPFObservation) -> SPFAction:

        prompt = self.qwen_model.build_prompt(self.instruction)
        response_txt = self.qwen_model.get_response(
            prompt=prompt,
            rgb_image=obs.rgb
        )

        points_data = json.loads(response_txt)
        if not points_data:
            raise ValueError("No points returned from VLM\n")

        point_info = points_data[0]
        
        # 获取目标点在图像中的相对位置，为计算像素坐标做准备
        y, x = point_info['point']
        pixel_x = int((x / 1000.0) * self.image_width)
        pixel_y = int((y / 1000.0) * self.image_height)

        vlm_depth = point_info.get("depth", 4)

        # 自适应深度距离
        if self.adaptive_mode:
            adaptive_depth = self._calculate_adaptive_depth(vlm_depth)
            depth_for_projection = adaptive_depth
        else:
            adaptive_depth = None
            depth_for_projection = vlm_depth / 10.0 * 2.0

        # 估算3D目标点
        x3d, y3d, z3d = self._reverse_project_point(
                (pixel_x, pixel_y), depth=depth_for_projection
            )

        action = SPFAction(
            dx=x3d,
            dy=y3d,
            dz=z3d,
            action_type="move",
            screen_x=pixel_x,
            screen_y=pixel_y,
        )

        if self.adaptive_mode:
            action.adaptive_depth = adaptive_depth  # 增加新的字段
            action.vlm_depth = vlm_depth

        print(f"\nIdentified single action: {point_info['label']}")
        print(f"2D Normalized: ({x}, {y})")
        print(f"2D Pixels: ({pixel_x}, {pixel_y})")
        print(f"VLM Depth: {vlm_depth}/10")
        if self.adaptive_mode:
            print(f"Adaptive Depth: {adaptive_depth:.2f}")
        print(f"3D Vector: ({x3d:.2f}, {y3d:.2f}, {z3d:.2f})")

        return action

    def _calculate_adaptive_depth(self, vlm_depth):
        """ 估算实际深度 
        
        根据VLM输出的深度尺度（尺度 1-10，在Prompt中规定），估算实际运动距离：
            1. 如果深度尺度为 1~2， 为了安全，不应该向前运动
            2. 如果深度尺度为 3~5： 认为接近目标，所以实际运动距离保证在 0.4m ~ 1m 之内
            3. 如果深度尺度大于5：  认为距离目标还较远，因此实际运动距离为 1m ~ 2m 之内
        """
        if vlm_depth <= 2:
            adaptive_depth = 0
            print(
                f"AirSim: VLM depth {vlm_depth}/10 → Adaptive depth {adaptive_depth} (No movement - too close)"
            )
        elif vlm_depth <= 5:
            adaptive_depth = (vlm_depth / 10.0) * 2
            print(
                f"AirSim: VLM depth {vlm_depth}/10 → Adaptive depth {adaptive_depth:.2f} (Careful movement)"
            )
        else:
            adaptive_depth = 1.0 + (vlm_depth - 5) / 5.0
            print(
                f"AirSim: VLM depth {vlm_depth}/10 → Adaptive depth {adaptive_depth:.2f} (Normal movement)"
            )

        return adaptive_depth

    def _reverse_project_point(self, point_2d: Tuple[int,int], depth: float = 1.0) -> Tuple[float, float, float]:
        """ 估算3D目标点 
        
        Args:
            screen_x 目标点在图像中的相对横向位置
            screen_y 目标点在图像中的相对纵向位置
            depth    预测的移动深度
        """

        screen_x, screen_y = point_2d

        # Center points
        center_x = self.image_width / 2
        center_y = self.image_height / 2

        # 计算目标点在图像坐标系（原点位于图像左上角，横轴向右为正，纵轴向下为正）中的像素坐标
        x_offset = screen_x - center_x
        y_offset = center_y - screen_y  # Flip Y axis

        # Calculate perspective scaling
        fov_factor = np.tan(np.radians(self.fov_horizontal / 2))

        # Scale by depth and FOV
        x = (x_offset / (self.image_width / 2)) * depth * fov_factor
        z = (y_offset / (self.image_height / 2)) * depth * fov_factor
        y = depth

        return (x, y, z)