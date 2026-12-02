import os
import base64
from openai import OpenAI
from openai.types.chat import ChatCompletionUserMessageParam
from dotenv import load_dotenv
from typing import List
import numpy as np

class CloudVLMClient:
    """ 统一的VLM API 代理

    为 VLM 做初始化、配置以及处理响应

    Args:
        model_name(str) 使用的模型版本
    """

    def __init__(self, model_name: str='qwen3.8-flash', enable_vlm_think: bool=False):
        self.model_name = model_name
        self.enable_thinking=enable_vlm_think
        # Load environment variables
        load_dotenv()

        self._init_qwen_client()

    def _init_qwen_client(self):
        """ Initialize OpenAI client with configurable base URL
        
        Qwen兼容OpenAI API，直接初始化OpenAI Client就行 [link](https://bailian.console.aliyun.com/cn-beijing/model/market/detail/qwen3.8-flash?serviceSite=asia-pacific-china&ref=list)
        """
        api_key = os.getenv('DASHSCOPE_API_KEY')
        if not api_key:
            raise ValueError("DASHSCOPE_API_KEY not found in environment variables")

        self.qwen_client = OpenAI(
            api_key=api_key,
            base_url='https://llm-nqs6z9ad6mvexfcr.cn-beijing.maas.aliyuncs.com/compatible-mode/v1'
        )

    def generate_response(self, prompt: str, image: np.ndarray) -> str:
        """
        Generate response from VLM with image and text prompt

        Args:
            prompt (str): Text prompt for the model
            image: Image data (numpy array)

        Returns:
            str: Raw response text from the model
        """
        # Encode image to base64
        import cv2

        _, buffer = cv2.imencode('.jpg', image)
        encoded_image = base64.b64encode(buffer).decode('utf-8')

        messages: List[ChatCompletionUserMessageParam] = [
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
            # extra_headers={
            #     "HTTP-Referer": "https://spf-web.pages.dev",
            #     "X-Title": "See, Point, Fly"
            # },
            model=self.model_name,
            messages=messages,
            temperature=0.4,
            max_tokens=8192,
            extra_body={"enable_thinking": self.enable_thinking}
        )

        return response.choices[0].message.content or ""

    @staticmethod
    def clean_response_text(response_text: str) -> str:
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