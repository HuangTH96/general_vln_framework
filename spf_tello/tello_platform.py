import queue
from collections import deque
import threading
import time
import os
from typing import Tuple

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

class TelloPlatform():
    def __init__(self, operational_mode = 'adaptive_mode'):
        self.tello = Tello()
        self.tello.connect()
        self.tello.streamon()

        # 提供实时画面
        self.frame_provider = RealtimeFrameProvider(self.tello)

        # 控制序列
        self.action_queue = queue.Queue()
        self.running = True
        self.action_history = deque(maxlen=5)

        self.default_speed = 100

        self.control_thread = threading.Thread(target=self._tello_control_loop)
        self.control_thread.daemon = True
        self.control_thread.start()

        # 保活线程
        self.keepalive_active = True
        self.last_command_time = time.time()
        self.keepalive_interval = 5
        # self.intensive_keepalive = False
        self.keepalive_thread = threading.Thread(target=self._keepalive_loop)
        self.keepalive_thread.daemon = True
        self.keepalive_thread.start()

        # Map abstract actions to Tello RC control parameters (left_right, forward_backward, up_down, yaw)
        # Format: (left_right_vel, forward_backward_vel, up_down_vel, yaw_vel)
        self.action_map = {
            "increase_throttle": (0, 0, self.default_speed, 0),  # Up
            "decrease_throttle": (0, 0, -self.default_speed, 0),  # Down
            "yaw_left": (0, 0, 0, -self.default_speed),  # Turn left
            "yaw_right": (0, 0, 0, self.default_speed),  # Turn right
            "roll_left": (-self.default_speed, 0, 0, 0),  # Left
            "roll_right": (self.default_speed, 0, 0, 0),  # Right
            "pitch_forward": (0, self.default_speed, 0, 0),  # Forward
            "pitch_back": (0, -self.default_speed, 0, 0),  # Backward
            "land": (
                0,
                0,
                0,
                0,
            ),  # Land (placeholder - actual land command handled separately)
            "takeoff": (
                0,
                0,
                0,
                0,
            ),  # Takeoff (placeholder - actual takeoff handled separately)
        }

        self.operational_mode = operational_mode
    # 
    def takeoff(self):
        self.tello.takeoff()

    def land(self):
        self.tello.land()

    def _tello_control_loop(self):
        """ 依次执行动作队列中的动作 """
        last_action = None

        while self.running:
            try:
                action = None
                try:
                    action = self.action_queue.get(timeout=0.1)
                except queue.Empty:
                    # 如果没有待执行动作了，就停止
                    self.tello.send_rc_control(0,0,0,0)
                    if last_action is not None:
                        last_action = None
                        print("没有需要执行的动作了，停止飞行！")
                    continue

                self._execute_tello_action(action)
                last_action = action

            except Exception as e:
                print(f"Tello control error: {e}")

                try:
                    self.tello.send_rc_control(0,0,0,0)
                except:
                    pass                    

    def _execute_tello_action(self, action_tuple: Tuple[str, int]):
        """ 执行一个飞行动作 """
        action, duration_ms = action_tuple

        # Handle special commands that aren't RC controls
        if action == "land":
            try:
                print("Landing drone")
                self.land()
                return
            except Exception as e:
                print(f"Landing failed: {e}")
                return

        if action == "takeoff":
            try:
                print("Taking off")
                self.takeoff()
                return
            except Exception as e:
                print(f"Takeoff failed: {e}")
                return

        # Handle regular RC commands
        if action in self.action_map:
            lr, fb, ud, yaw = self.action_map[action]
            try:
                print(f"执行动作： {action}，持续 {duration_ms} ms")

                # Record start time
                start_time = time.time()

                # Send RC command to Tello
                self.tello.send_rc_control(lr, fb, ud, yaw)

                # Hold for duration
                time.sleep(duration_ms / 1000.0)

                # Record time before stopping
                before_stop_time = time.time()

                # Stop movement after duration
                self.tello.send_rc_control(0, 0, 0, 0)

                # Calculate and Print actual durations
                actual_duration_ms = (before_stop_time - start_time) * 1000
                print(f"完成！\n 实际飞行时间: {actual_duration_ms:.0f}ms 期望飞行时间：{duration_ms:+.1f}ms")

                # Small pause between actions
                time.sleep(0.1)

            except Exception as e:
                print(f"Tello action failed: {e}")
                # Safety: try to stop the drone
                self.tello.send_rc_control(0, 0, 0, 0)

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
                    self.tello.send_keepalive

                if curr_time - last_status_time > status_interval:
                    bat, temp, height, flight_time = self._check_drone_status()
                    last_status_time = curr_time
                    print(f"当前电量：{bat}\n 当前温度：{temp}\n 当前飞行高度：{height}\n 飞行时长：{flight_time}\n")

            except Exception as e:
                print(f"保活线程失败：{e}")

            time.sleep(self.keepalive_interval)

    def _check_drone_status(self):
        """Check and print comprehensive drone status (obstacle_mode only)"""
        try:
            bat = self.tello.get_battery()
            temp = self.tello.get_temperature()
            height = self.tello.get_height()
            flight_time = self.tello.get_flight_time()

            # print(
            #     f"[TELLO STATUS] Battery: {bat}%, Temp: {temp}°C, Height: {height}cm, Flight time: {flight_time}s"
            # )

            if bat < 20:
                print(f"[TELLO WARNING] Battery level critical! Only {bat}\n")

            return bat, temp, height, flight_time
        except Exception as e:
            print(f"[TELLO ERROR] Status check failed: {e}")
            return None

    def to_action_queue(self, action_tuple):
        """ 将动作压入 动作队列，等待执行 """
        self.action_queue.put(action_tuple)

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
            self.tello.land()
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
        if self.control_thread.is_alive():
            self.control_thread.join(timeout=1.0)

        if self.keepalive_thread.is_alive():
            self.keepalive_thread.join(timeout=1.0)

        # TODO: 动作队列执行线程

        print(f"TelloController ({self.operational_mode}) stopped and cleaned up")

    def wait_for_queue_empty(self, timeout=30, debug=False):
        """Wait until action queue is empty or timeout occurs"""
        start_time = time.time()
        if debug:
            print(f"Queue size before waiting: {self.action_queue.qsize()}")

        while not self.action_queue.empty():
            if debug:
                print(f"Queue not empty, remaining items: {self.action_queue.qsize()}")

            remaining = timeout - (time.time() - start_time)
            if remaining <= 0:
                print("Warning: Timed out waiting for action queue to empty")
                return False
            time.sleep(0.1)  # Short sleep to prevent CPU spinning

        if debug:
            print(f"Queue emptied after {time.time() - start_time:.2f} seconds")
        return True
