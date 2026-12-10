import queue, time, threading
from enum import Enum
from tello_types import *

from tello_platform import TelloPlatform

class FlightState(Enum):
    GROUNDED = 'grounded'   # 在地面，不发 rc
    MANUAL = 'manual'       # 飞行中，摇杆控制（松杆即悬停）
    AUTO = 'auto'           # 飞行中，执行 cmd_queue
    KILLED = 'killed'       # 已急停，必须 reset() 才能再起飞

class FlightFSM:
    """
    
    Args:
        - drone TelloPlatform 负责调用tello api，实现飞机的控制和数据读取
        - manual_ctrl 手动控制配置，用于将摇杆数据转换成tello api需要的速度（VelCmd）
        - rate_hz 读取摇杆指令的频率，直接影响操控“手感”。数值越大，控制得越灵敏，但受限于UDP响应延迟和网络传输延迟；
    """
    def __init__(self, drone: TelloPlatform, manual_ctrl: ManualCtrl, rate_hz=20):
        self.drone = drone
        self.ctrl = manual_ctrl

        self.cmd_queue: "queue.Queue[VelCmd]" = queue.Queue()       # 只接受 VelCmd 类型指令
        self.state = FlightState.GROUNDED                           # 飞机一开始在地面上
        self.period = 1.0 / rate_hz                                 # 每50ms发一次指令
        self._cur_cmd = None                                        # 当前正在执行的指令
        self._cmd_end = 0.0                                         # 当前指令的结束时间

        self._running = False                                       # 状态机运行线程的起停Flag
        self._thread = None

        self.disconnected_timeout = 15                              # 与虚拟摇杆断开连接后，15s后自动降落
    # ---------- 生命周期 ----------
    def start(self):
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _stop_fsm(self):
        self._running = False

        # 从未启动，视作停止
        if self._thread is None:
            return True

        # 终止线程
        self._thread.join(timeout=10.0)
        
        # 检查是否终止成功
        if self._thread.is_alive():
            print("[FlightFSM WARNING] FSM 线程未能及时退出!\n")
            return False
        
        # FSM关闭成功后，tello可能还在执行指令，这里强制停止飞行
        try: 
            self.drone.send_rc(0,0,0,0)
        except Exception:
            pass
        
        return True
    
    def stop(self):
        fsm_stopped = self._stop_fsm()

        if fsm_stopped:
            self.drone.stop()
        else:
            print('[FlightFSM WARNING] FSM 未停止，未关闭Tello，请手动检查飞机状态！')

    def reset(self):
        """ 急停后显式复位 """
        if self.state == FlightState.KILLED:
            self.state = FlightState.GROUNDED

    # ---------- 外部接口 ----------
    def to_cmd_queue(self, cmd: VelCmd) -> bool:
        """ 仅在 AUTO 状态下接受指令
        
        Returns:
            是否添加成功
        """

        if self.state != FlightState.AUTO:
            print(f"当前模式 {self.state.value}，拒绝添加指令到队列\n")
            return False

        self.cmd_queue.put(cmd)
        return True

    def set_auto(self, offboard: bool) -> bool:
        """ 切换自动/手动。
        
        借鉴 px4ctrl：切入自动前要求摇杆回中 
        """
        if self.state not in (FlightState.MANUAL, FlightState.AUTO):
            print(f"[FlightFSM WARNING] 当前模式：{self.state}，不能切换 MANUAL MODE 或者 OFFBOARD MODE \n")
            return False
        
        if offboard:                                            # 1. 想要从 MANUAL MODE 切入 OFFBOARD MODE
            if self.state == FlightState.AUTO:                  # 如果已经是 OFFBOARD MODE，则保持不变
                print('[FlightFSM WARNING] 当前已经是 OFFBOARD MODE！\n')
                return True
            
            if not self.ctrl.check_connection(): return False   # 断连时不许切入OFFBOARD MODE

            if any(self.ctrl.get_rc()):                         # 如果还在动摇杆，则不能直接进入OFFBOARD MODE
                print("摇杆未回中，拒绝切入自动模式")
                return False

            self._clean_cmd_queue()                             # 否则，清空指令队列，进入 OFFBOARD MODE        
            self.state = FlightState.AUTO 
        else:                                                   # 2. OFFBOARD MODE -> MANUAL MODE
            self._abort_auto()                                  # 立刻中断当前指令，并清空指令队列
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
                    try:
                        self.drone.emergency()
                        self.state = FlightState.KILLED
                    except Exception as e2:
                        print(f"急停也失败: {e2}\n")
            time.sleep(max(0.0, self.period - (time.time() - t0)))

    def _step(self):
        events = self.ctrl.pop_events()

        # 事件优先级 kill > land > hover > takeoff > fly with rc
        if StickEvent.KILL in events:                       # 1. 保证紧急杀死的第一优先级
            self._abort_auto()
            self.drone.emergency()
            self.ctrl.set_stick(StickStatus())              # 将摇杆值归零，保证状态切换后都是从 零速度 开始
            self.state = FlightState.KILLED
            return
        if self.state == FlightState.KILLED:
            return                      # 等 reset()

        flying = self.state in (FlightState.MANUAL, FlightState.AUTO)

        if StickEvent.LAND in events and flying:            # 2. 如果在MANUAL CTRL或者OFFBOARD MODE中要求降落
            self._abort_auto()
            self.ctrl.set_stick(StickStatus())              # 将摇杆值归零，保证状态切换后都是从 零速度 开始
            self.drone.land()           # 阻塞数秒

            # 确认落地后再更改飞行状态
            deadline = time.time() + 10     # 等待10s
            while self.drone.is_flying and time.time() < deadline:
                time.sleep(0.1)
            self.state = FlightState.GROUNDED
            return
        
        if StickEvent.HOVER in events and flying:           # 3. 如果在MANUAL CTRL或者OFFBOARD MODE中要求悬停
            self._abort_auto()
            self.ctrl.set_stick(StickStatus())              # 将摇杆值归零，保证状态切换后都是从 零速度 开始
            self.drone.send_rc(0, 0, 0, 0)
            self.state = FlightState.MANUAL
            return
        
        if StickEvent.TAKEOFF in events and self.state == FlightState.GROUNDED:     # 4. 如果在地面上，要求起飞
            if not self.ctrl.check_connection():
                print('输入源未连接，拒绝起飞')
                return
            self.ctrl.set_stick(StickStatus())              # 将摇杆值归零，保证状态切换后都是从 零速度 开始
            self.drone.takeoff()        # 阻塞数秒
            # TODO： 检查 TelloPlatform 是否有这个方法
            self.state = FlightState.MANUAL if self.drone.is_flying else self.state
            return

        if self.state == FlightState.MANUAL:                # 5. 如果是手动遥控
            if self.ctrl.check_connection():
                self.drone.send_rc(*self.ctrl.get_rc())         # 从 ManualCtrl 中读取 rc 数值，发送给tello
            else:                                           
                self.drone.send_rc(0,0,0,0)                 # 如果发现断开连接，则保持不动
                if self.ctrl.disconnected_for() > self.disconnected_timeout:     # 断连15秒后，直接降落
                    self.ctrl.send_event(StickEvent.LAND)
        elif self.state == FlightState.AUTO:                # 6. 如果是OFFBOARD
            self._step_auto()   

    def _step_auto(self):
        """ 从指令队列中读取指令发送给tello
        
        执行完一条指令，直接进入下一条指令；如果执行时间每到，就继续执行当前指令。
        """
        now = time.time()
        if self._cur_cmd is None:                                           # 如果当前没有指令
            try:
                self._cur_cmd = self.cmd_queue.get_nowait()                 # 从指令队列的对首拿一条（FIFO规则，也就是最旧的一条）
                self._cmd_end = now + self._cur_cmd.duration_ms / 1000      # 指令结束时间
            except queue.Empty:                                             # 如果队列是空的        
                self.drone.send_rc(0, 0, 0, 0)                              # 则悬停
                return
            
        c = self._cur_cmd                                                                
        if now >= self._cmd_end:                                            # 如果时间到了，则结束指令    
            self._cur_cmd = None                                            # 将指令设置成None                             
            return self._step_auto()                                        # 进入下一个指令
        else:
            self.drone.send_rc(c.lr_vel, c.fb_vel, c.ud_vel, c.yaw_vel)     # 如果时间没到，就继续执行

    def _clean_cmd_queue(self):
        """ 清空指令等待队列 """
        while not self.cmd_queue.empty():   # 如果指令队列里还有指令
            try:
                self.cmd_queue.get_nowait() # 将指令依次取出丢弃
            except queue.Empty:
                break

    def _abort_auto(self):
        """ 丢掉正在执行的指令，并清空还没执行的指令队列 """
        
        self._cur_cmd = None    # 将当前执行的指令（VelCmd）设置成None，保证 _step_auto 下一个周期不会按找这个速度发rc
        self._clean_cmd_queue() 
        