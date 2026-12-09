import queue, time, threading
from enum import Enum
from tello_types import *

from djitellopy import Tello

class FlightState(Enum):
    GROUNDED = 'grounded'   # 在地面，不发 rc
    MANUAL = 'manual'       # 飞行中，摇杆控制（松杆即悬停）
    AUTO = 'auto'           # 飞行中，执行 cmd_queue
    KILLED = 'killed'       # 已急停，必须 reset() 才能再起飞

class FlightFSM:
    def __init__(self, drone: Tello, manual_ctrl: ManualCtrl, rate_hz=20):
        self.drone = drone
        self.ctrl = manual_ctrl

        self.cmd_queue: "queue.Queue[VelCmd]" = queue.Queue()
        self.state = FlightState.GROUNDED       # 飞机一开始在地面上
        self.period = 1.0 / rate_hz
        self._cur_cmd = None
        self._cmd_end = 0.0
        self._running = False
        self._thread = None

    # ---------- 生命周期 ----------
    def start(self):
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=2.0)

    def reset(self):
        """ 急停后显式复位 """
        if self.state == FlightState.KILLED:
            self.state = FlightState.GROUNDED

    # ---------- 外部接口 ----------
    def to_cmd_queue(self, cmd: VelCmd):
        self.cmd_queue.put(cmd)

    def set_auto(self, enter_offboard: bool) -> bool:
        """ 切换自动/手动。
        
        借鉴 px4ctrl：切入自动前要求摇杆回中 
        """
        if self.state not in (FlightState.MANUAL, FlightState.AUTO):
            return False
        
        if enter_offboard:
            if any(self.ctrl.get_rc()):
                # 如果还在手动操作，则不能直接进入OFFBOARD MODE
                print("摇杆未回中，拒绝切入自动模式")
                return False
            self.state = FlightState.AUTO
        else:
            # 退出OFFBOARD MODE，进入手动操作模式
            self._abort_auto()
            self.state = FlightState.MANUAL
        return True

    # ---------- 主循环 ----------
    def _loop(self):
        while self._running:
            t0 = time.time()
            try:
                self._step()
            except Exception as e:
                print(f"FSM 异常: {e}")
                try:
                    self.drone.send_rc(0, 0, 0, 0)
                except Exception:
                    # TODO: 无法执行指令，且无法悬停，应该直接杀死
                    self.drone.emergency()
                    # pass
            time.sleep(max(0.0, self.period - (time.time() - t0)))

    def _step(self):
        events = self.ctrl.pop_events()

        # 1. 事件，优先级 kill > land > hover > takeoff
        if StickEvent.KILL in events:
            self._abort_auto()
            self.drone.emergency()
            self.ctrl.set_stick(StickStatus())
            self.state = FlightState.KILLED
            return
        if self.state == FlightState.KILLED:
            return                      # 等 reset()

        flying = self.state in (FlightState.MANUAL, FlightState.AUTO)

        if StickEvent.LAND in events and flying:
            self._abort_auto()
            self.ctrl.set_stick(StickStatus())
            self.drone.land()           # 阻塞数秒
            self.state = FlightState.GROUNDED
            return
        if StickEvent.HOVER in events and flying:
            self._abort_auto()
            self.ctrl.set_stick(StickStatus())
            self.drone.send_rc(0, 0, 0, 0)
            self.state = FlightState.MANUAL
            return
        if StickEvent.TAKEOFF in events and self.state == FlightState.GROUNDED:
            self.ctrl.set_stick(StickStatus())
            self.drone.takeoff()        # 阻塞数秒
            self.state = FlightState.MANUAL
            return

        # 2. 按状态发 rc，全程只有这一处
        if self.state == FlightState.MANUAL:
            self.drone.send_rc(*self.ctrl.get_rc())
        elif self.state == FlightState.AUTO:
            self._step_auto()

    def _step_auto(self):
        now = time.time()
        if self._cur_cmd is None:
            try:
                self._cur_cmd = self.cmd_queue.get_nowait()
                self._cmd_end = now + self._cur_cmd.duration_ms / 1000
            except queue.Empty:
                self.drone.send_rc(0, 0, 0, 0)
                return
        c = self._cur_cmd
        if now >= self._cmd_end:
            self._cur_cmd = None
            self.drone.send_rc(0, 0, 0, 0)
        else:
            self.drone.send_rc(c.lr_vel, c.fb_vel, c.ud_vel, c.yaw_vel)

    def _abort_auto(self):
        self._cur_cmd = None
        while not self.cmd_queue.empty():
            try:
                self.cmd_queue.get_nowait()
            except queue.Empty:
                break