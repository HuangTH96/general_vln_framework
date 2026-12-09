import queue
from collections import deque
import threading
import time
from typing import NamedTuple

import numpy as np
import cv2
from djitellopy import Tello

class RealtimeFrameProvider:
    """
    Dedicated provider that continuously updates and provides the latest frame from Tello.
    Ensures that any frame access is getting the absolute most recent camera view.
    """

    def __init__(self, tello):
        self.tello = tello
        self.latest_frame = None
        self.frame_lock = threading.Lock()
        self.running = True
        self.frame_count = 0
        self.initialization_delay = (
            5.0  # Seconds to wait before starting frame grabbing
        )

        print(
            f"Initializing frame provider (waiting {self.initialization_delay}s for camera)..."
        )
        time.sleep(self.initialization_delay)  # Allow camera time to stabilize

        # Start background thread for frame updates
        self.update_thread = threading.Thread(target=self._update_frame_loop)
        self.update_thread.daemon = True
        self.update_thread.start()

    def _update_frame_loop(self):
        """ 每 0.05s 更新一张图片 """
        retry_count = 0
        max_retries = 5
        retry_delay = 0.5

        while self.running:
            try:
                # Get frame read object (avoiding frequent recreation)
                frame_read = self.tello.get_frame_read()
                if frame_read and frame_read.frame is not None:
                    frame = (
                        frame_read.frame.copy()
                    )  # Make a copy to avoid reference issues

                    if frame is not None and frame.size > 0:
                        frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                        with self.frame_lock:
                            self.latest_frame = frame
                            self.frame_count += 1
                            retry_count = 0  # Reset retry count on success

                # Use a slower update rate to reduce resource contention
                # TODO: frame_sample_interval=0.05 写入config文件
                time.sleep(0.05)  # 20fps is plenty for our needs

            except Exception as e:
                retry_count += 1
                if retry_count <= max_retries:
                    print(
                        f"Frame update error (retry {retry_count}/{max_retries}): {e}"
                    )
                    time.sleep(retry_delay)
                else:
                    print(f"Frame update failed after {max_retries} retries: {e}")
                    # Don't spam logs with errors, wait longer between retries after max is reached
                    time.sleep(1.0)

    def get_frame(self):
        """Get the absolute latest frame"""
        with self.frame_lock:
            if self.latest_frame is None:
                # Return blank frame as fallback
                blank = np.zeros((720, 960, 3), dtype=np.uint8)
                cv2.putText(
                    blank,
                    "No frame available",
                    (50, 50),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    1,
                    (255, 0, 0),
                    2,
                )
                return blank
            return self.latest_frame.copy()

    def get_frame_count(self):
        """Get the number of frames processed since startup"""
        with self.frame_lock:
            return self.frame_count

    def stop(self):
        """Stop the frame provider"""
        self.running = False
        if self.update_thread.is_alive():
            self.update_thread.join(timeout=1.0)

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

class TelloPlatform():
    def __init__(self, operational_mode = 'adaptive_mode', max_attempts=15, delay=1.0):
        self.tello = Tello()
        self.tello.connect()
        self.tello.streamon()

        # 提供实时画面
        self.frame_provider = RealtimeFrameProvider(self.tello)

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

    def start(self):
        """ 统一的启动入口 """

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
                    self.tello.send_keepalive()

                if curr_time - last_status_time > status_interval:
                    pose, bat, temp, height, flight_time = self._check_drone_status()
                    last_status_time = curr_time
                    print(f"当前姿态： {pose}\n 当前电量：{bat}\n 当前温度：{temp}\n 当前飞行高度：{height}\n 飞行时长：{flight_time}\n")

            except Exception as e:
                print(f"保活线程失败：{e}")

            time.sleep(self.keepalive_interval)

    def _check_drone_status(self):
        """Check and print comprehensive drone status (obstacle_mode only)"""
        try:
            pose = self.tello.query_attitude()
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
        self.tello.takeoff()

    def land(self):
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
            return self.frame_provider.get_frame()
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

        finally:
            cv2.destroyWindow(window_name)
    
    def stop(self):
        """Stop the drone and cleanup"""
        # Stop keepalive thread 
        self.keepalive_active = False
        self.running = False

        # Stop the drone movement
        try:
            self.tello.send_rc_control(0, 0, 0, 0)
        except:
            pass

        # Land if still flying
        try:
            self.land()
        except:
            pass

        # Stop video stream
        try:
            self.tello.streamoff()
        except:
            pass

        # Stop frame provider
        if hasattr(self, "frame_provider"):
            self.frame_provider.stop()

        # Stop threads
        if self.execute_thread.is_alive():
            self.execute_thread.join(timeout=1.0)

        if self.keepalive_thread.is_alive():
            self.keepalive_thread.join(timeout=1.0)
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
                    raise ValueError("执行飞行动作： {command} 失败！\n")
                
                last_command = command

            except Exception as e:
                print(f"Tello execute error: {e}")

                try:
                    self.tello.send_rc_control(0,0,0,0)
                except:
                    pass                    

    # def _execute_command(self, command: VelCmd):
    #     """ 执行一个飞行动作 """

    #     try:
    #         self.move_by_vel(command)
    #     except Exception as e:
    #         raise ValueError("执行飞行动作: {command} 失败！\n")

    def to_cmd_queue(self, command):
        """ 将动作压入 动作队列，等待执行 """
        self.command_queue.put(command)

    # def wait_for_queue_empty(self, timeout=30, debug=False):
    #     """Wait until command queue is empty or timeout occurs"""
    #     start_time = time.time()
    #     if debug:
    #         print(f"Queue size before waiting: {self.command_queue.qsize()}")

    #     while not self.command_queue.empty():
    #         if debug:
    #             print(f"Queue not empty, remaining items: {self.command_queue.qsize()}")

    #         remaining = timeout - (time.time() - start_time)
    #         if remaining <= 0:
    #             print("Warning: Timed out waiting for command queue to empty")
    #             return False
    #         time.sleep(0.1)  # Short sleep to prevent CPU spinning

    #     if debug:
    #         print(f"Queue emptied after {time.time() - start_time:.2f} seconds")
    #     return True








