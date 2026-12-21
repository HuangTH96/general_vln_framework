""" 调用 QWEN3.8-FLASH """
import os
import base64
import time

from openai import OpenAI
import cv2

class QwenModel:
    def __init__(self):
        self.client = OpenAI(
            api_key = os.getenv('DASHSCOPE_API_KEY'),
            base_url="https://llm-nqs6z9ad6mvexfcr.cn-beijing.maas.aliyuncs.com/compatible-mode/v1",
        )

    def build_prompt(self, instruction: str):
        prompt = f"""You are a drone navigation expert analyzing a drone camera view.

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
        - Your accuracy in point placement is critical for navigation success"""

        return prompt
    
    def get_response(self, prompt: str, rgb_image) -> str:

        # 编辑图像.
        bgr_image = cv2.cvtColor(rgb_image, cv2.COLOR_RGB2BGR)
        _, buffer = cv2.imencode('.jpg', bgr_image)
        encoded_image = base64.b64encode(buffer).decode('utf-8')

        message = [
            {
                "role": "user",
                "content": [
                    {"type": "text", "text": prompt},
                    {
                        "type": "image_url",
                        "image_url": {
                            "url": f"data:image/jpeg;base64,{encoded_image}"
                        }
                    }
                ]
            }
        ]

        print(f"Calling Qwen...\n")
        start = time.time()
        response = self.client.chat.completions.create(
            model="qwen3.8-flash",
            messages=message,
            temperature=0.4,
            max_tokens=8192
        )

        print(f"Cost {time.time() - start} seconds!\n")
        return self._clean_response_text(response.choices[0].message.content) or ""

    def _clean_response_text(self, response_text: str) -> str:
        """Clean response text from markdown formatting"""
        if "```json" in response_text:
            json_start = response_text.find("```json") + 7
            json_end = response_text.find("```", json_start)
            response_text = response_text[json_start:json_end].strip()
        elif "```" in response_text:
            json_start = response_text.find("```") + 3
            json_end = response_text.find("```", json_start)
            response_text = response_text[json_start:json_end].strip()
        return response_text