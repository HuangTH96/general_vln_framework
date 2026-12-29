"""普通 Ryze Tello 的 DJITelloPy 适配器。所有控制指令按机体系 FLU 输入。"""
#代码编写：使用保活线程加条件变量
from contextlib import ExitStack
import logging
import math
import threading
import time

import numpy as np

from sim.platform.base_platform import BasePlatform
from sim.platform.sim_types import VelCmd


_LOG = logging.getLogger(__name__)
_ZERO = (0, 0, 0, 0)


def _positive(value, name):
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} 必须为有限正数")
    return value


class TelloPlatform(BasePlatform):
    """连接后提供 RGB 图传。只有显式调用 takeoff() 才会起飞。"""

    _RC_PERIOD = 1 / 20
    _KEEPALIVE_PERIOD = 5.0

    def __init__(self, config):
        self.ip = config.get("tello_ip", "192.168.10.1")
        self.linear_gain = _positive(config.get("rc_linear_gain", 100.0), "rc_linear_gain")
        self.yaw_gain = _positive(config.get("rc_yaw_gain", 1.0), "rc_yaw_gain")
        self.idle_timeout = _positive(config.get("idle_timeout_s", 60.0), "idle_timeout_s")
        self.frame_timeout = _positive(config.get("frame_timeout_s", 5.0), "frame_timeout_s")

        # 同一把锁串行化 SDK 操作。等待下一个 RC 周期或视频帧时释放锁，
        # 让 hover / land / stop 可以立即取消运动。
        self._cv = threading.Condition()  #Condition 叫作条件变量，作用是协调 move_by_vel() 和 _keepalive()
        self.client = None
        self._reader = None
        self._worker = None
        self._fault = None
        self._needs_land = False
        self._motion = None
        self._last_rc = 0.0
        self._last_activity = 0.0

    def _create_client(self):
        # 只使用 AirSim 或做离线测试时无需安装 DJITelloPy。
        from djitellopy import Tello

        class SessionTello(Tello):
            # 2.5.0 的 __del__ 会再次调用 end()，按 IP 删除此时的新连接。
            # 连接回滚和 stop() 都显式调用 end()，只允许清理本次会话一次。
            _ended = False

            def end(self):
                if not self._ended:
                    self._ended = True
                    super().end()

        return SessionTello(host=self.ip, retry_count=1)

    def connect(self) -> None:
        """进入 SDK 模式，等待状态包并打开前视图传，不起飞。"""
        with self._cv:
            if self.client is not None:
                raise RuntimeError("Tello 已连接，请先调用 stop()")
            client = self._create_client()
            with ExitStack() as rollback:  #上下文管理器栈，用于注册清理动作
                rollback.callback(client.end) #如果中间任何一步抛出异常（比如 client.connect() 失败），已经注册的清理动作会自动执行，从而避免已连接的 Tello 没有关闭而导致资源泄漏。
                client.connect()
                rollback.callback(client.streamoff)
                client.streamon()
                # 队列模式没有 SDK 的初始占位黑帧，仅保留最新一帧。
                reader = client.get_frame_read(with_queue=True, max_queue_len=1)
                worker = threading.Thread(
                    target=self._keepalive, args=(client,), name="tello-keepalive", daemon=True
                )
                worker.start()
                self.client, self._reader, self._worker = client, reader, worker
                self._fault = None
                rollback.pop_all() #会移除并取消所有已注册的回调（返回一个可以自行管理的栈对象，这里直接丢弃了）。它表示：“流程已经成功，不再需要回滚。”

    def _require_connected(self):
        if self.client is None:
            raise RuntimeError("Tello 尚未连接，请先调用 connect()")
        # 推理结束和保活线程可能同时抢锁。即使上层先拿到锁，也不能执行过期动作。
        if self._needs_land and self._motion is None and self._fault is None:
            if time.monotonic() >= self._last_activity + self.idle_timeout:
                self._abort_flight(TimeoutError("Tello 空中空闲超时"))
        if self._fault is not None:
            raise RuntimeError("Tello 控制已中止，请先调用 stop()") from self._fault

    def get_rgb(self) -> np.ndarray:
        """等待本次请求之后解码的 RGB 帧，避免使用运动前或断流前的旧画面。"""
        with self._cv:
            self._require_connected()
            reader = self._reader
            _ = reader.frame  # 出队，丢弃可能已过期的缓存帧
            deadline = time.monotonic() + self.frame_timeout
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("Tello 未收到新视频帧，请检查 UDP 11111 图传")
                self._cv.wait(min(0.01, remaining))
                self._require_connected()
                if reader is not self._reader or reader.stopped:
                    raise RuntimeError("Tello 图传已停止")
                frame = reader.frame
                if frame is None:
                    continue
                if frame.dtype != np.uint8 or frame.ndim != 3 or frame.shape[2] != 3 or not frame.size:
                    raise ValueError("Tello 图像应为 (H, W, 3) 的 uint8 RGB 数组")
                self._last_activity = time.monotonic()
                # DJITelloPy 2.5.0 使用 PyAV 的 to_image()，已经是 RGB。
                return frame.copy()

    def _flu_to_rc(self, cmd: VelCmd):    #这个映射关系还没有完全确定
        """FLU 前/左/上/左转 -> Tello 右/前/上/顺时针。增益需实机标定。"""
        def channel(value, gain):
            if not math.isfinite(value):
                raise ValueError("VelCmd 不能包含 NaN 或无穷大")
            return round(max(-100, min(100, value * gain)))

        return (
            channel(-cmd.vy, self.linear_gain),
            channel(cmd.vx, self.linear_gain),
            channel(cmd.vz, self.linear_gain),
            channel(-cmd.yaw_rate, self.yaw_gain),
        )

    def _send_rc(self, rc):
        # DJITelloPy 2.5.0 静默跳过间隔 <= 1 ms 的调用，尤其要确保末尾归零。
        delay = self._last_rc + 0.002 - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        # SDK 在发包前已计时。即使松键中断了发送，也要为下一条归零指令留出间隔。
        try:
            self.client.send_rc_control(*rc)
        finally:
            self._last_rc = time.monotonic()

    def takeoff(self) -> None:
        """使用 Tello 原生起飞高度，不读取 AirSim 的 takeoff_altitude。"""
        with self._cv:
            self._require_connected()
            if self._needs_land:
                raise RuntimeError("Tello 已起飞或尚未确认降落")
            # 起飞命令可能已执行但应答丢失。不能只依赖 SDK 的 is_flying。
            self._needs_land = True
            try:
                self.client.takeoff()
            except BaseException:
                self._land()
                raise
            self._last_activity = self._last_rc = time.monotonic()
            self._cv.notify_all()

    def _zero_motion(self):
        self._motion = None
        self._cv.notify_all()
        self._send_rc(_ZERO)
        self._last_activity = time.monotonic()

    def _hover(self):
        try:
            self._zero_motion()
        except BaseException as exc:
            # 无法确认已停止运动，锁定本次连接并尝试降落。
            self._abort_flight(exc)
            raise

    def hover(self) -> None:
        with self._cv:
            self._require_connected()
            if self._needs_land:
                self._hover()

    def move_by_vel(self, cmd: VelCmd) -> None:
        """持续发送 RC，阻塞指定秒数。其他线程可用 hover/land/stop 中断。"""
        duration = _positive(cmd.duration_s, "duration_s")
        rc = self._flu_to_rc(cmd)
        with self._cv:
            self._require_connected()
            if not self._needs_land:
                raise RuntimeError("请先调用 takeoff()")
            if self._motion is not None:
                raise RuntimeError("Tello 正在执行另一条运动指令")
            motion = object()
            deadline = time.monotonic() + duration
            self._motion = motion
            try:
                while time.monotonic() < deadline:
                    self._send_rc(rc)
                    remaining = deadline - time.monotonic()
                    if self._cv.wait_for(
                        lambda: self._motion is not motion,
                        timeout=min(remaining, self._RC_PERIOD),
                    ):
                        raise InterruptedError("Tello 运动被中断")
            finally:
                if self._motion is motion:
                    self._hover()

    def _land(self):
        if not self._needs_land:
            return
        try:
            try:
                # 降落前仍尝试归零，持续失败也必须执行 land，不能递归触发中止。
                self._zero_motion()
            finally:
                self.client.land()
                self._needs_land = False
        except BaseException as exc:
            if self._fault is None:
                self._fault = exc
            raise

    def land(self) -> None:
        with self._cv:
            self._land()

    def _abort_flight(self, error):
        self._fault = error
        _LOG.error("%s，尝试降落", error)
        try:
            self._land()
        except Exception:
            _LOG.exception("Tello 降落过程出现异常")

    def _keepalive(self, client):
        """空中空闲时发送零 RC。保活本身不能延长上层的空闲期限。"""
        with self._cv:
            while self.client is client and self._fault is None:
                if not self._needs_land or self._motion is not None:
                    self._cv.wait()
                    continue
                now = time.monotonic()
                timeout_at = self._last_activity + self.idle_timeout
                heartbeat_at = self._last_rc + self._KEEPALIVE_PERIOD
                if now >= timeout_at:
                    self._abort_flight(TimeoutError("Tello 空中空闲超时"))
                elif now >= heartbeat_at:
                    try:
                        self._send_rc(_ZERO)
                    except Exception as exc:
                        self._abort_flight(exc)
                else:
                    self._cv.wait(min(timeout_at, heartbeat_at) - now)

    def stop(self) -> None:
        """取消运动，尝试降落并释放图传与连接。允许重复调用。"""
        # 先释放条件锁再 join，避免线程等待同一把锁而死锁。
        with ExitStack() as cleanup, self._cv:
            if self.client is None:
                return
            cleanup.callback(self._worker.join)
            with ExitStack() as release:
                release.callback(self.client.end)
                release.callback(self.client.streamoff)
                try:
                    self._land()
                finally:
                    self.client = self._reader = self._worker = None
                    self._fault = None  # 释放异常回溯对旧客户端的引用。
                    self._needs_land = False
                    self._cv.notify_all()
