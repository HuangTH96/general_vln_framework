import threading
import time

import numpy as np
import cv2
from djitellopy import Tello

class TelloPlatform():
    def __init__(self, max_attempts=15, delay=1.0):
        self.tello = Tello()
        self.tello.connect()
        self.tello.streamon()

        self.lock = threading.Lock()    # Tello的指令回复没有编号,所以对于需要等待确认消息的指令来说,无论是针对哪条指令的回复,都会认为是对自己的回复,也就是串包. 这里对每条需要等待回复的调用,都加统一把锁,防止串包

        # 提供实时画面
        self.frame_reader = self.tello.get_frame_read()

        # 等待相机稳定
        if not self._wait_for_camera_ready(max_attempts=max_attempts,delay=delay):
            raise RuntimeError("Camera not ready!\n")

        self.running = False                
        self.status_thread = None

    def start(self):
        """ 启动状态循环线程 """

        # 防止重复启动
        if self.running:
            return

        self.running = True
        # self.keepalive_active = True
        self.status_thread = threading.Thread(
            target=self._status_loop, daemon=True
        )
        self.status_thread.start()

    def _status_loop(self):
        """ 每30s打印一次飞机状态 """
        while self.running:
            status = self.check_drone_status()
            if status:
                pose, bat, temp, height, flight_time = status
                print(f"姿态：{pose} 电量：{bat} 温度：{temp} 高度：{height} 飞行时长：{flight_time}")
            time.sleep(30)

    def check_drone_status(self):
        """Check and print comprehensive drone status (obstacle_mode only)"""
        try:
            pose = {
                'roll': self.tello.get_roll(),
                'pitch': self.tello.get_pitch(),
                'yaw': self.tello.get_yaw()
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

    @property
    def is_flying(self):
        return self.tello.is_flying
    
# --------------- 基础动作 --------------- #
    def takeoff(self):
        with self.lock:
            self.tello.takeoff()

    def land(self):
        with self.lock:
            self.tello.land()

    def send_rc(self, lr, fb, ud, yaw):
        self.tello.send_rc_control(lr, fb, ud, yaw)

    def emergency(self):
        self.tello.emergency()
        self.tello.is_flying = False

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
        """ 实时显示机载画面，按 q 退出 """
        try:
            while True:
                frame = self.capture_frame()
                if frame is None:
                    time.sleep(0.01)
                    continue

                cv2.imshow(window_name, cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))

                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break
        finally:
            cv2.destroyWindow(window_name)
    
    def stop(self):
        """Stop the drone and cleanup"""

        self.running = False

        if self.status_thread:
            self.status_thread.join(timeout=1.0)

        if self.tello.is_flying:
            try:
                self.land()
            except Exception as e:
                print(f"降落失败: {e}\n")

        self.tello.end()    # 内部会 streamoff        
    







