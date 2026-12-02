from spf.base.base_policy import BasePolicy
# from spf.spf_observation import SPFObservation
from spf.spf_action import SPFAction
from spf.utils import load_config
from spf.cloud_vlm_client import CloudVLMClient

import json
import numpy as np
from typing import Tuple

class SPFPolicy(BasePolicy):
    def __init__(
            self,
            cfg_path='config_airsim.yaml'
    ):
        super().__init__()
        cfg = load_config(cfg_path)
        self.adaptive_mode = cfg.get('adaptive_mode', False)

        self.cloud_vlm = CloudVLMClient(cfg.get('model_name'), cfg.get('enable_vlm_think'))

        self.img_height = cfg.get('img_height', 720)
        self.img_width = cfg.get('img_width', 960)
        self.fov_horizontal = cfg.get('fov_horizontal', 90)

    def reason(self, instruction: str, obs: np.ndarray) -> SPFAction:
        """ 推理核心

        构造提示词 -> vlm.generate -> 清洗并解析JSON -> 深度换算 -> 反投影成SPFAction

        Args:
            instruction:    自然语言指令
            obs:            SPFObservation 包含图像和视野范围

        Returns:
            SPFAction       
        """

        prompt = self._build_prompt(instruction)
        response: str = self.cloud_vlm.generate_response(prompt, obs)

        res=self.cloud_vlm.clean_response_text(response)
        print(f"Qwen Response is: {res}\n")

        # 提取VLM预测的目标像素信息
        points_data = json.loads(res)
        if not points_data:
            raise ValueError("No points returned from VLM")
        point_info = points_data[0]
        y, x = point_info["point"]
        vlm_depth = point_info.get("depth", 4)

        x_3d, z_3d, depth_adaptive = self.convert_to_3d(x, y, vlm_depth)

        action = SPFAction(
            dx = x_3d,
            dy = z_3d,
            dz = depth_adaptive,
            action_type="move",      # TODO: 不应该只有 move_by_velocity 和 turn_yaw 么
            screen_x=int((x/1000)*self.img_width),
            screen_y=int((y/1000)*self.img_height),
            adaptive_depth=depth_adaptive,
            vlm_depth=vlm_depth
        )

        print(f"\nIdentified single action: {point_info['label']}")
        print(f"VLM预测的2D目标: ({x}, {y}) 和 深度:{vlm_depth}\n")

        if self.adaptive_mode:
            print(f"采用深度自适应模式,自适应深度为: {depth_adaptive:.2f}")
        print(f"3D Vector: ({x_3d:.2f}, {depth_adaptive:.2f}, {z_3d:.2f})")

        return action
    
    def _build_prompt(self, instruction: str) -> str:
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
            * 1: Object is very close/large in frame
            * 10: Object is far away/small in frame

        IMPORTANT:
        - Place the point PRECISELY on the center of the target object
        - Choose the largest/closest matching object if multiple exist
        - Assess the depth based on how much of the frame the object occupies
        - Your accuracy in point placement is critical for navigation success
        """

        return prompt


    def convert_to_3d(self, x: int, y: int, vlm_depth: int) -> Tuple[float, float, float]:
        """ 将VLM预测的目标信息转换到3D空间中

        VLM输出的目标是在图像坐标系中的.

        图像坐标系: 水平向右为X轴正方向,竖直向上为Y轴正方向;
        世界坐标系: 水平向右为X轴正方向,竖直向下为Z轴正方向,向前为Y轴正方向

        Args:
            x           在图像坐标系中,VLM预测的相对位移[左/右]
            y           在图像坐标系中,VLM预测的相对位移[上/下]
            vlm_depth   在图像坐标系中,VLM预测的相对位移[前/后]

        Returns:
            x_3d        在世界坐标系中,调整后的左右相对位移
            z_3d        在世界坐标系中,调整后的上下相对位移
            depth       在世界坐标系中,调整后的前后相对位移
        """
        try:
            depth = self._calculate_adaptive_depth(vlm_depth)

            # 将目标在图像坐标系中归一
            center_x = self.image_width / 2
            center_y = self.image_height / 2
            x_offset = x - center_x
            y_offset = center_y - y     # 图像坐标系中的Y坐标轴对应世界坐标系中的Z坐标轴,因为世界坐标系中向下为正,所以这里更换一下符号

            w_half = depth * np.tan(np.radians(self.fov_horizontal / 2))    # 视野半径

            x_3d = (x_offset / (self.image_width / 2)) * w_half
            z_3d = (y_offset / self.img_height / 2) * w_half
            return (x_3d, z_3d, depth)
        
        except Exception as e:
            print(f"Error in convert_to_3d: {e}\n")
            return (0.0, 1.0, 0.0)

    def _calculate_adaptive_depth(self, vlm_depth):
        """ 调整VLM预测的深度

        如果预测深度小于2m，则不运动；(2, 5] 之间乘0.2； 大于5时，除以5
        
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