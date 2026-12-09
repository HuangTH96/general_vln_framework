import queue
from collections import deque
import threading
import time
from typing import NamedTuple
from dataclasses import dataclass, field
from enum import Enum

import numpy as np
import cv2
from djitellopy import Tello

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

    def set_stick(self, stick: StickStatus):
        """ 传入遥控指令
        
        整体替换，保证四个轴同一时刻一致 
        """
        with self._lock:
            self.stick = stick

    def get_rc(self) -> tuple:
        """ 将遥控指令转变成tello的速度指令
        
        Returns:
            返回 (lr, fb, ud, yaw)，范围 [-100, 100] 
        """

        with self._lock:
            s = self.stick

        def convert(v, sens):
            v = max(-1.0, min(1.0, v))      # 保证 stick 的数值在 [-1,1]
            sens = max(1, min(10, sens))    # 保证 sens 的数值在 [1, 10]
            return int(v * sens * 10)

        return (convert(s.roll, self.roll_sens),
                convert(s.pitch, self.pitch_sens),
                convert(s.throttle, self.throttle_sens),
                convert(s.yaw, self.yaw_sens))

    def adjust_sensitivity(self, name: str, delta: int):
        """ 调整灵敏度
        
        例：ctrl.adjust_sensitivity('yaw_sens', -1) 将yaw方向的灵敏度降低1 
        """
        if name not in ('roll_sens', 'pitch_sens', 'yaw_sens', 'throttle_sens'):
            raise ValueError(f"未知灵敏度: {name}")
        
        setattr(self, name, max(1, min(10, getattr(self, name) + delta)))

    def send_event(self, event:StickEvent):
        # TODO: 为什么又调用了依次StickEvent?
        self._event.put(StickEvent(event))

    def pop_event(self) -> set:
        events = set()
        while True:
            try:
                events.add(self._events.get_nowait())
            except queue.Empty:
                return events


class TelloPlatform():
    def __init__(self, mode = 'manual_mode', max_attempts=15, delay=1.0):
        self.tello = Tello()
        self.tello.connect()
        self.tello.streamon()

        self.lock = threading.Lock()    # Tello的指令回复没有编号,所以对于需要等待确认消息的指令来说,无论是针对哪条指令的回复,都会认为是对自己的回复,也就是串包. 这里对每条需要等待回复的调用,都加统一把锁,防止串包

        # 提供实时画面
        # self.frame_provider = RealtimeFrameProvider(self.tello)
        self.frame_reader = self.tello.get_frame_read()

        # 等待相机稳定
        if not self._wait_for_camera_ready(max_attempts=max_attempts,delay=delay):
            raise RuntimeError("Camera not ready!\n")

        # 控制序列和控制线程
        self.command_queue: "queue.Queue[VelCmd]" = queue.Queue()  
        self.command_history = deque(maxlen=5)
        self.default_speed = 100

        self.running = False                
        self.execute_thread = None

        # 保活线程
        self.keepalive_active = True
        self.keepalive_thread = None
        self.keepalive_interval = 5         # 每隔5s发送一次保活指令

        # 控制模式
        if mode == 'manual_mode':
            print("Start in Manual Mode\n")
            self.manual_ctrl = ManualCtrl()
            self.manual_events

    def start(self):
        """ 统一的启动入口 
        
        只管理保活线程和执行线程,实时画面提供的线程单独管理
        """

        # 防止重复启动
        if self.running:
            return

        self.running = True
        self.keepalive_active = True

        self.execute_thread = threading.Thread(
            target=self._commands_execute_loop, daemon=True
        )
        self.keepalive_thread = threading.Thread(
            target=self._keepalive_loop, daemon=True
        )

        self.execute_thread.start()
        self.keepalive_thread.start()

# --------------- 保活线程 --------------- #
    def _keepalive_loop(self):
        """ 防止Tello自动降落
        
        Tello在15s内接收不到任何控制信号就会降落
        """

        last_status_time = 0
        status_interval = 30  # Check and print status every 30 seconds

        while self.running and self.keepalive_active:
            try:
                curr_time = time.time()

                if self.tello.is_flying:
                    with self.lock:
                        self.tello.send_keepalive()

                if curr_time - last_status_time > status_interval:
                    pose, bat, temp, height, flight_time = self.check_drone_status()
                    last_status_time = curr_time
                    print(f"当前姿态： {pose}\n 当前电量：{bat}\n 当前温度：{temp}\n 当前飞行高度：{height}\n 飞行时长：{flight_time}\n")

            except Exception as e:
                print(f"保活线程失败：{e}")

            time.sleep(self.keepalive_interval)

    def check_drone_status(self):
        """Check and print comprehensive drone status (obstacle_mode only)"""
        try:
            pose = {
                'roll', self.tello.get_roll(),
                'pitch', self.tello.get_pitch(),
                'yaw', self.tello.get_yaw()
            }
            bat = self.tello.get_battery()
            temp = self.tello.get_temperature()
            height = self.tello.get_height()
            flight_time = self.tello.get_flight_time()

            if bat < 20:
                print(f"[TELLO WARNING] Battery level critical! Only {bat}\n")

            return pose, bat, temp, height, flight_time
        except Exception as e:
            print(f"[TELLO ERROR] Status check failed: {e}")
            return None
            
# --------------- 基础动作 --------------- #
    def takeoff(self):

        with self.lock:
            self.tello.takeoff()

    def land(self):

        with self.lock:
            self.tello.land()

    def move_by_vel(self, command: VelCmd):
        """ 开环定时速度控制
        
        以指定的速度，运动`duration_ms`
        """

        self.tello.send_rc_control(
            left_right_velocity=command.lr_vel,
            forward_backward_velocity=command.fb_vel,
            up_down_velocity=command.ud_vel,
            yaw_velocity=command.yaw_vel
        )

        time.sleep(command.duration_ms/1000)

        self.tello.send_rc_control(0,0,0,0)

    def capture_frame(self):
        """ Capture the absolute latest frame from Tello camera """
        try:
            # Use the frame provider to get the latest frame
            frame = self.frame_reader.frame
            
            if frame is None:
                print(f"Error capturing Tello frame: frame is None!\n")
                return None
            return frame.copy()
        
        except Exception as e:
            print(f"Error capturing Tello frame: {e}")
            # Return a blank image with error message as fallback
            blank = np.zeros((720, 960, 3), dtype=np.uint8)
            cv2.putText(
                blank,
                "Tello camera error",
                (50, 50),
                cv2.FONT_HERSHEY_SIMPLEX,
                1,
                (255, 0, 0),
                2,
            )
            return blank

    def _wait_for_camera_ready(self, max_attempts=15, delay=1.0):
        """ Wait until Tello can provide valid frames

        Args:
            max_attempts:   Maximum number of frame capture attempts
            delay:          Delay between attempts in seconds
        
        Returns:
            bool:           True if camera is ready, False if failed after max attempts

        """
        print("\nWaiting for camera to initialize...\n")

        for attempt in range(1, max_attempts + 1):
            print(f"Checking camera (attempt {attempt}/{max_attempts})...")

            frame = self.capture_frame()

            # Skip checking blank frames
            if frame is None or np.sum(frame) == 0:
                print(f"Received blank frame, retrying in {delay} seconds...")
                time.sleep(delay)
                continue

            # Check if frame is valid and not the error placeholder
            try:
                # Convert to grayscale for text detection
                gray = cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY)
                # Check if the frame has actual content (non-zero standard deviation)
                std_dev = np.std(gray)
                print(f"Frame standard deviation: {std_dev:.2f}")

                if std_dev > 10:  # TODO: 需要更有效的判定方式
                    print("Camera ready!")
                    return True
            except Exception as e:
                print(f"Error checking frame: {e}")

            print(f"Camera not ready yet, waiting {delay} seconds...")
            time.sleep(delay)

        print(
            "Warning: Camera initialization timed out. Video stream may not be working properly."
        )
        return False


    def show_stream(self, window_name='TelloCamera'):
        """ 实时显示机载画面 
        
        直接调用该函数，可以启动机载画面；调用 stop 时自动杀死画面
        """
        # if not self._wait_for_camera_ready(max_attempts=15, delay=1.0):
        #     raise RuntimeError("Camera not ready!")

        try:
            while self.running:
                frame = self.capture_frame()
                cv2.imshow(window_name, cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))

                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break

        finally:
            cv2.destroyWindow(window_name)
    
    def stop(self):
        """Stop the drone and cleanup"""
        # Stop keepalive thread 
        self.keepalive_active = False
        self.running = False

        if self.execute_thread:
            self.execute_thread.join(timeout=1.0)      # 等当前动作做完

        if self.keepalive_thread:
            self.keepalive_thread.join(timeout=1.0)

        if self.tello.is_flying:
            try:
                self.land()
            except Exception as e:
                print(f"降落失败: {e}\n")

        self.tello.end()    # 内部会 streamoff        
# --------------- 指令执行 --------------- #
    def _commands_execute_loop(self):
        """ 依次执行指令队列中的动作 """
        last_command = None

        while self.running:
            try:
                command = None
                try:
                    command = self.command_queue.get(timeout=0.1)
                except queue.Empty:
                    # 如果没有待执行动作了，就停止
                    self.tello.send_rc_control(0,0,0,0)
                    if last_command is not None:
                        last_command = None
                        print("没有需要执行的动作了，停止飞行！")
                    continue

                try:
                    self.move_by_vel(command=command)
                except Exception as e:
                    raise ValueError(f"执行飞行动作： {e} 失败！\n")
                
                last_command = command

            except Exception as e:
                print(f"Tello execute error: {e}")

                try:
                    self.tello.send_rc_control(0,0,0,0)
                except:
                    pass                    

    def to_cmd_queue(self, command):
        """ 将动作压入 动作队列，等待执行 """
        self.command_queue.put(command)








