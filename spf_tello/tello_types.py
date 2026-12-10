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
    """ 记录一次性事件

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
    # _last_update: float = field(default_factory=time.time, repr=False)

    # 断连保护
    _last_heartbeat: float = field(default=0.0, repr=False)
    heartbeat_timeout: float = 0.5       # 超过0.5s接受不到 heartbeat，就判断为断连
    _was_connected: bool = field(default=False, repr=False)        # 虚拟摇杆在检测连接(check_connection)时的连接状态

    # ------------------------------ 断连保护 ----------------------------- #
    # ** 由外部输入源调用 **
    def heartbeat(self):
        with self._lock:
            self._last_heartbeat = time.time()

    def check_connection(self) -> bool:
        """ 用于判断是否连接虚拟摇杆
        
        当超过0.5s检测不到heartbeat，则判断断开连接
        """
        with self._lock:
            is_connected =  time.time() - self._last_heartbeat <= self.heartbeat_timeout
            
            if is_connected != self._was_connected:     # 如果连接状态发生变化，则发出警告，并将变化后的状态保存
                if is_connected:
                    self.stick = StickStatus()          # 防止重连成功后按照之前的摇杆值继续运动    
                    print("[ManualCtrl] 虚拟摇杆已连接")  
                else:
                    print("[ManualCtrl WARNING] 虚拟摇杆已经断开连接！\n")
                self._was_connected = is_connected
            
            return is_connected
    
    def disconnected_for(self) -> float:
        """ 已经断连多久（秒）
        
        从timeout开始算。也就是实际断连时间为 gap + self.heartbeat_timeout
        """
        with self._lock:
            gap = time.time() - self._last_heartbeat

        return max(0.0, gap - self.heartbeat_timeout)

    # ---------------------------- 读取摇杆信号、转变FSM需要的信号 ------------------------ #
    def set_stick(self, stick: StickStatus):
        """ 传入遥控指令
        
        整体替换，保证四个轴同一时刻一致 
        """
        with self._lock:
            self.stick = stick
            self._last_heartbeat = time.time()      # 接收到摇杆指令也算heartbeat

    def _convert(self, v, sens):
        v = max(-1.0, min(1.0, v))      # 保证 stick 的数值在 [-1,1]
        sens = max(1, min(10, sens))    # 保证 sens 的数值在 [1, 10]
        return int(v * sens * 10)
    
    def get_rc(self) -> tuple:
        """ 将遥控指令转变成tello的速度指令
        
        Returns:
            返回 (lr, fb, ud, yaw)，范围 [-100, 100] 
        """

        is_connected = self.check_connection()
        
        with self._lock:
            s = self.stick
            
        if not is_connected:        # 如果连接不成功，则保持不动
            return (0,0,0,0)
        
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