from typing import List
import os
import base64
from dotenv import load_dotenv

import numpy as np
import re
import cv2
from openai import OpenAI

from utils import load_config


class VLMModel:
    """ VLMModel
    
    调用云端部署的qwen3.8-flash，从回复中提取出干净的json格式

    Attributes:
        config      配置文件
        qwen_client qwen3.8_flash 代理
    """
    def __init__(self, cfg_path: str):
        self.config = load_config(cfg_path)
        self.model_name = self.config.get('model_name', 'qwen3.8_flash')
        if self.model_name == "qwen3.8_flash":
            self._init_qwen_client()
        else:
            raise ValueError(f'Only support qwen3.8_flash VLM, but get: {self.config['model_name']}')

    def _init_qwen_client(self):
        """ Initialize OpenAI client with configurable base URL
                
        Qwen兼容OpenAI API，直接初始化OpenAI Client就行 [link](https://bailian.console.aliyun.com/cn-beijing/model/market/detail/qwen3.8-flash?serviceSite=asia-pacific-china&ref=list)
        """
        base_url = os.getenv('BASE_URL')
        if not base_url:
            raise ValueError('BASE_URL not found in the environment variables')
        
        api_key = os.getenv('DASHSCOPE_API_KEY')
        if not api_key:
            raise ValueError("DASHSCOPE_API_KEY not found in environment variables")

        self.qwen_client = OpenAI(
            api_key=api_key,
            base_url=base_url,
            timeout=self.config.get("timeout", 30.0),       # 闭环里不能无限等
            max_retries=self.config.get("max_retries", 1)
        )

    def _clean_response_text(self, response_text: str) -> str:
        """ 去掉 markdown 围栏和前后多余文字, 截取第一个完整的 JSON 对象。"""
        text = response_text.strip()
        fence = re.search(r"```(?:json)?\s*(.*?)```", text, re.S)
        if fence:
            text = fence.group(1).strip()

        start = text.find("{")
        if start == -1:
            return text

        depth, in_str, esc = 0, False, False
        for i in range(start, len(text)):
            ch = text[i]
            if in_str:
                if esc:
                    esc = False
                elif ch == "\\":
                    esc = True
                elif ch == '"':
                    in_str = False
            elif ch == '"':
                in_str = True
            elif ch == "{":
                depth += 1
            elif ch == "}":
                depth -= 1
                if depth == 0:
                    return text[start:i + 1]
        return text[start:]
    
    def generate_response(self, prompt: str, image_rgb: np.ndarray) -> str:
        """
        Generate response from VLM with image and text prompt

        Args:
            prompt (str): Text prompt for the model
            image: Image data (numpy array)

        Returns:
            str: Raw response text from the model
        """

        bgr = cv2.cvtColor(image_rgb, cv2.COLOR_RGB2BGR)
        # Encode image to base64
        ok, buffer = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 90])

        if not ok:
            raise RuntimeError("JPEG 编码失败！")
        encoded_image = base64.b64encode(buffer).decode('utf-8')

        messages: List[dict] = [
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

        response = self.deepseek_client.chat.completions.create(
            model=self.model_name,
            messages=messages,
            temperature=0.4,
            max_tokens=self.config.get('max_tokens', 8192),
            extra_body={"enable_thinking": self.config.get('enable_thinking', False)}
        )

        content = response.choices[0].message.content or ""
        return self._clean_response_text(content)