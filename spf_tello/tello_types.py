from dataclasses import dataclass, field
from enum import Enum
import threading
import queue
from typing import NamedTuple
import time

class VelCmd(NamedTuple):
    """ 速度指令

    用于开环定时速度控制 `move_by_vel`

    fileds:
        lr_vel      左右运动速度【-100~100】
        fb_vel      前后运动速度【-100~100】
        ud_vel      上下运动速度【-100~100】
        yaw_vel     偏航速度
        duration_ms 运动时间【ms】
    """
    lr_vel: float
    fb_vel: float
    ud_vel: float
    yaw_vel: float
    duration_ms: int

@dataclass(frozen=True)
class StickStatus:
    """ 记录摇杆状态
    
    记录摇杆发出的连续数据

    Attibutes:
        - roll pitch yaw throttle, 归一化的摇杆状态 [-1.0, 1.0]，虚拟摇杆直接给连续值
    """

    roll: float = 0.0       # 左右
    pitch: float = 0.0      # 前后
    yaw: float = 0.0
    throttle: float = 0.0   # 上下

class StickEvent(str, Enum):
    """ 记录摇杆状态

    记录事件级状态    
    """
    TAKEOFF = 'takeoff'
    LAND = 'land'
    HOVER = 'hover'
    KILL = 'kill'

@dataclass
class ManualCtrl:
    """ 手动控制配置
    
    摇杆是速度指令，松杆自动刹停悬停（类似 PX4 Position Mode）
    

    Attibutes:
        - *_sens 灵敏度, 取值范围为1~10. 取1时,该方向最大绝对速度只有10, 最小绝对速度为0; 取10时,最大绝对速度为100, 最小绝对速度为0
        - _lock 用于保证roll, pitch, yaw, throttle 数据同步
    """
    stick: StickStatus = field(default_factory=StickStatus)

    roll_sens: int = 5          # 1~10，对应最大速度 10~100
    pitch_sens: int = 5
    yaw_sens: int = 5
    throttle_sens: int = 5

    _lock: threading.Lock = field(default_factory=threading.Lock, repr=False)
    _events: queue.Queue = field(default_factory=queue.Queue, repr=False)
    _last_update: float = field(default_factory=time.time, repr=False)

    def set_stick(self, stick: StickStatus):
        """ 传入遥控指令
        
        整体替换，保证四个轴同一时刻一致 
        """
        with self._lock:
            self.stick = stick
            self._last_update = time.time()

    def _convert(v, sens):
        v = max(-1.0, min(1.0, v))      # 保证 stick 的数值在 [-1,1]
        sens = max(1, min(10, sens))    # 保证 sens 的数值在 [1, 10]
        return int(v * sens * 10)
    
    def get_rc(self) -> tuple:
        """ 将遥控指令转变成tello的速度指令
        
        Returns:
            返回 (lr, fb, ud, yaw)，范围 [-100, 100] 
        """

        with self._lock:
            s = self.stick
            stale = time.time() - self._last_update > 0.3

        if stale:
            return (0,0,0,0)
        else:
            return (self._convert(s.roll, self.roll_sens),
                    self._convert(s.pitch, self.pitch_sens),
                    self._convert(s.throttle, self.throttle_sens),
                    self._convert(s.yaw, self.yaw_sens))

    def adjust_sensitivity(self, name: str, delta: int):
        """ 调整灵敏度
        
        例：ctrl.adjust_sensitivity('yaw_sens', -1) 将yaw方向的灵敏度降低1 
        """
        if name not in ('roll_sens', 'pitch_sens', 'yaw_sens', 'throttle_sens'):
            raise ValueError(f"未知灵敏度: {name}")
        
        setattr(self, name, max(1, min(10, getattr(self, name) + delta)))

    def send_event(self, event:StickEvent):
        self._events.put(StickEvent(event))

    def pop_events(self) -> set:
        events = set()
        while True:
            try:
                events.add(self._events.get_nowait())
            except queue.Empty:
                return events