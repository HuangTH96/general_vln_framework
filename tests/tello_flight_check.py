"""Tello 验收。默认仅地面检查，--takeoff 起飞悬停，增加 --interactive 后按键测试。"""

import argparse
import csv
import json
import logging
import math
import sys
import threading
import time
from contextlib import ExitStack
from datetime import datetime
from importlib import metadata
from pathlib import Path
from statistics import median
from unittest.mock import patch


def _horizontal_moves(speed, rc):
    # 预期 RC 独立于平台增益，保留发包前的方向和幅度检查。
    return {
        "forward": ((speed, 0, 0, 0), (0, rc, 0, 0)),
        "back":    ((-speed, 0, 0, 0), (0, -rc, 0, 0)),
        "left":    ((0, speed, 0, 0), (-rc, 0, 0, 0)),
        "right":   ((0, -speed, 0, 0), (rc, 0, 0, 0)),
    }


# 按住 W/S/A/D 的速度与点按 P 的固定航段分开设置。
MANUAL_HORIZONTAL_SPEED = .40
MANUAL_HORIZONTAL_RC = 40
MANUAL_YAW_RATE = 40
MANUAL_YAW_RC = 40
MOVES = {
    **_horizontal_moves(MANUAL_HORIZONTAL_SPEED, MANUAL_HORIZONTAL_RC),
    "up":       ((0, 0, .20, 0), (0, 0, 20, 0)),
    "down":     ((0, 0, -.20, 0), (0, 0, -20, 0)),
    "yaw-left": ((0, 0, 0, MANUAL_YAW_RATE), (0, 0, 0, -MANUAL_YAW_RC)),
    "yaw-right": ((0, 0, 0, -MANUAL_YAW_RATE), (0, 0, 0, MANUAL_YAW_RC)),
}
SQUARE_MOVES = _horizontal_moves(speed=.20, rc=20)
SQUARE = ("forward", "left", "back", "right")
KEYS = {"w": "forward", "s": "back", "a": "left", "d": "right",
        "r": "up", "f": "down", "q": "yaw-left", "e": "yaw-right"}
MENU = ("在 Tello 控制窗口按住 W/S 前后  A/D 左右  R/F 升降  Q/E 左右转，松开归零\n"
        f"手动水平目标 {MANUAL_HORIZONTAL_SPEED:.2f} m/s（RC {MANUAL_HORIZONTAL_RC}），"
        f"Q/E 转向 RC 幅值 {MANUAL_YAW_RC}，实际速度和角速度待标定。\n"
        "点按 P 正方形  空格 中断并悬停  K 重计保活  T 8 秒超时降落  X/Esc 降落退出\n"
        "短暂卡顿后自动解锁，重新按键即可。失焦后需按空格恢复。空闲 5 秒测悬停，18 秒测保活，60 秒超时降落。")
OUTPUT = Path("outputs/tello_checks")
ZERO = (0, 0, 0, 0)
FIELDS = ("bat", "h", "tof", "yaw", "pitch", "roll", "vgx", "vgy", "vgz", "time", "temph")
# 实验阈值，不代表厂家保证。记录到每份报告，便于跨次比较。
LIMITS = dict(start_battery_pct=40, abort_battery_pct=25, state_gap_s=.5,
              min_state_hz=5, min_frame_hz=5, max_frame_wait_s=1.0,
              min_height_cm=30, max_height_cm=175, hover_height_drift_cm=25,
              hover_yaw_drift_deg=10, rc_hz=[16, 24], max_rc_gap_s=.12,
              max_zero_delay_s=.12, heartbeat_s=[4.5, 5.5], landing_cm=15,
              baseline_s=.4, response_min_s=.5, response_speed_raw=2,
              response_height_cm=15, response_yaw_deg=5)
COUNTDOWN_S = 3.0
LAND_CHECK_S = 1.25
GROUND_S = 3.0
SETTLE_S = 1.5  # 只用于正方形各航段结束后的稳定观察。
TAKEOFF_WAIT_S = 3.0
HOVER_S = 5.0
KEEPALIVE_S = 18.0
TIMEOUT_S = 8.0


def log(*args, **kwargs):
    # 终端或管道关闭不应阻止降落和释放资源。
    try:
        print(*args, **kwargs)
    except (OSError, ValueError):
        pass


class CheckFailed(RuntimeError):
    pass


def require(condition, message):
    if not condition:
        raise CheckFailed(message)


def angle_delta(end, start):
    return (end - start + 180) % 360 - 180


class LandRequested(Exception):
    """操作者请求降落或取消起飞。"""


class HoverRequested(Exception):
    """立即终止当前动作序列。"""


class Released(Exception):
    """在下一次非零 RC 之前停止，由平台的 finally 执行归零。"""


def score_move(events, expected, start, duration):
    """独立检查本地实际发送序列，包括中途被零 RC 覆盖、停顿及尾部归零。"""
    require(len(events) >= 3 and events[-1][1] == ZERO, "动作末尾缺少零 RC")
    active = events[:-1]
    require(all(rc == expected for _, rc in active), "动作 RC 方向/数值有误或中途归零")
    stamps = [t for t, _ in active]
    require(0 <= stamps[0] - start <= .1, "首条运动 RC 延迟过大")
    require(stamps[-1] < start + duration + .05, "动作到期后仍在发运动 RC")
    zero_delay = events[-1][0] - start - duration
    gaps = [b - a for a, b in zip(stamps, stamps[1:] + [events[-1][0]])]
    require(-.01 <= zero_delay <= LIMITS["max_zero_delay_s"], "归零时间超出容差")
    require(max(gaps) <= LIMITS["max_rc_gap_s"], "运动 RC 有过长间隙")
    hz = len(active) / duration
    lo, hi = LIMITS["rc_hz"]
    require(lo <= hz <= hi, f"RC 频率 {hz:.1f} Hz 超出范围")
    return dict(rc_hz=hz, max_rc_gap_s=max(gaps), zero_delay_s=zero_delay)


def score_response(name, samples, start, end):
    """只看非零 RC 窗口内的新状态，不把松键后的漂移归给本次按键。"""
    if name in ("up", "down"):
        fields, threshold, label = ("h",), LIMITS["response_height_cm"], "升降"
    elif name.startswith("yaw-"):
        fields, threshold, label = ("yaw",), LIMITS["response_yaw_deg"], "转动"
    else:
        fields, threshold, label = ("vgx", "vgy"), LIMITS["response_speed_raw"], "水平运动"

    before = [s for t, s in samples if start - LIMITS["baseline_s"] <= t < start]
    active = [s for t, s in samples if start <= t < end]
    result = dict(status="INCONCLUSIVE", samples=len(active), baseline_samples=len(before),
                  signal=label, reason="动作过短或遥测样本不足")
    if end - start < LIMITS["response_min_s"] or len(before) < 2 or len(active) < 3:
        return result
    for state in before + active:
        for field in fields:
            value = state.get(field)
            if not isinstance(value, (int, float)) or not math.isfinite(value):
                result["reason"] = f"{field} 缺失或无效"
                return result

    # 水平速度轴向和符号尚未标定。要求同一分量持续变化，不能用倾斜代替平移。
    result["peaks"] = {}
    observed = False
    for field in fields:
        base = median(s[field] for s in before)
        if field == "yaw":
            # 直接对跨越 ±180° 的读数取中位数会得到错误的基线。
            ref = before[-1][field]
            base = ref + median(angle_delta(s[field], ref) for s in before)
            changes = [angle_delta(s[field], base) for s in active]
        elif field == "h":
            sign = 1 if name == "up" else -1
            changes = [max(0, sign * (s[field] - base)) for s in active]
        else:
            # 已在移动时难以归因。±1 的小幅波动或减速至零也不能算新运动。
            if abs(base) >= threshold:
                result["reason"] = "动作前已有明显水平速度"
                return result
            changes = [s[field] - base if abs(s[field]) >= threshold else 0 for s in active]
        result["peaks"][field] = max(map(abs, changes))
        if any(a * b > 0 and min(abs(a), abs(b)) >= threshold
               for a, b in zip(changes, changes[1:])):
            observed = True
    if observed:
        result.update(status="OBSERVED", reason=f"观察到{label}响应")
    else:
        result.update(status="NO_RESPONSE", reason=f"未观察到持续的{label}响应")
    return result


def score_idle(events, start, end):
    require(all(rc == ZERO for _, rc in events), "空闲期出现非零 RC")
    times = [start] + [t for t, _ in events]
    lo, hi = LIMITS["heartbeat_s"]
    intervals = [b - a for a, b in zip(times, times[1:])]
    require(intervals and all(lo <= d <= hi for d in intervals) and end - times[-1] <= hi,
            f"保活间隔异常，观察到 {intervals}")
    return intervals


def score_keepalive(beats, start, end):
    require(end - start >= KEEPALIVE_S and len(beats) >= 3, "保活观察不足 18 秒或后台零 RC 不足三次")
    require(all(start < t <= end for t in beats), "保活时间超出观察窗口")
    return score_idle([(t, ZERO) for t in beats], start, end)


class Telemetry:
    """只轮询 SDK 本地缓存，绝不发送查询命令。2.5.0 每个新状态包替换一次字典。"""

    def __init__(self, client, clock):
        self.client = client
        self.now = clock
        self.samples = []
        self.error = None
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._run, name="test-telemetry", daemon=True)

    def _run(self):
        try:
            previous = self.client.get_current_state()  # 首次缓存不能证明状态仍在更新
            while True:
                # WSL / Python 3.8 的 Event.wait 可能因系统时钟回拨而阻塞采样。
                time.sleep(.02)
                if self.done.is_set():
                    return
                state = self.client.get_current_state()
                if state is previous:
                    continue
                previous = state
                for key in ("bat", "h", "yaw"):
                    require(math.isfinite(state[key]), f"无效遥测字段 {key}")
                require(0 <= state["bat"] <= 100, "无效电量")
                self.samples.append((self.now(), {k: state.get(k) for k in FIELDS}))
        except Exception as exc:
            self.error = exc

    def close(self):
        self.done.set()
        self.thread.join()

    def recent(self, start, end=None):
        end = self.now() if end is None else end
        samples = [(t, s) for t, s in self.samples if start <= t <= end]
        require(self.error is None, f"遥测错误 {self.error}")
        require(samples, "没有新状态包，请检查 UDP 8890")
        stamps = [start] + [t for t, _ in samples] + [end]
        gap = max(b - a for a, b in zip(stamps, stamps[1:]))
        require(gap <= LIMITS["state_gap_s"], f"状态更新间隔 {gap:.2f}s 过长")
        return [s for _, s in samples], gap


class Trial:
    def __init__(self, platform, case, output, keys=None):
        self.platform = platform
        self.case = case
        self.output = output
        self.keys = keys
        self.manual_key = None
        self.heartbeats = []
        self.origin = time.monotonic()
        self.rc = []
        self.events = []
        self.telemetry = None
        self.allowed = None
        self.land_started = None
        self.land_ack = None
        self.io_failure = None
        self.attempted = False
        self.errors = []
        items = ("hover", "keepalive", *MOVES, "square", "timeout") if keys else ("hover",)
        self.checks = {} if case == "ground" else dict.fromkeys(items, "NOT_RUN")
        self.rc_checks = {}
        self.report = dict(case=case, checks=self.checks, rc_checks=self.rc_checks,
                           idle_windows=[], completed=False,
                           limits=LIMITS, steps=[], errors=self.errors,
                           started=datetime.now().astimezone().isoformat(), python=sys.version.split()[0])

    def now(self):
        return time.monotonic() - self.origin

    def event(self, kind, **data):
        self.events.append(dict(t=self.now(), event=kind, **data))

    def phase(self, name):
        log(f"[{self.now():5.1f}s] {name}", flush=True)
        self.report["phase"] = name
        self.event("phase", name=name)

    def fail(self, exc):
        detail = f"{self.report.get('phase', '初始化')} / {type(exc).__name__} {exc}"
        self.errors.append(detail)
        self.event("error", detail=detail)
        log(f"FAIL  {detail}", file=sys.stderr, flush=True)

    def observe(self, stack):
        client = self.platform.client
        send = client.send_command_without_return
        land = client.land

        def checked_send(command):
            # 在 SDK 的限频器之后记录。额外拦截方向错误、越界或没有计划的非零 RC。
            if command != "rc 0 0 0 0" and self.allowed is not None:
                # 在进入 SDK 发包前接受中断，move_by_vel 的 finally 仍会归零。
                self.busy_key()
                if self.manual_key and not self.keys.holding(self.manual_key):
                    raise Released
            t = self.now()
            try:
                parts = command.split()
                require(parts and parts[0] == "rc", f"意外无应答命令 {command}")
                rc = tuple(map(int, parts[1:]))
                if rc != ZERO:
                    require(self.allowed is not None and rc == self.allowed[0]
                            and t <= self.allowed[1] and self.land_started is None,
                            f"已拦截计划外运动 {rc}")
                    state = self.guard()
                    if self.manual_key:
                        height = state["h"] - self.ground_h
                        if ((self.manual_key == "f" and height <= 55)
                                or (self.manual_key == "r" and height >= 140)):
                            raise Released
                result = send(command)
            except Released:
                raise
            except BaseException as exc:
                self.io_failure = f"RC 发送异常 {exc}"
                self.event("send_failed", command=command, reason=str(exc))
                raise
            sent_at = self.now()
            self.rc.append((sent_at, rc))
            worker = threading.current_thread() is self.platform._worker
            if worker and rc == ZERO:
                self.heartbeats.append(sent_at)
            self.event("rc_sent", rc=rc, requested_s=t, sent_s=sent_at, worker=worker)
            return result

        def observed_land():
            if self.land_started is None:
                self.land_started = self.now()
            self.event("land_request")
            try:
                result = land()
            except BaseException as exc:
                self.io_failure = f"曾有降落命令失败 {exc}"
                self.event("land_failed", reason=str(exc))
                raise
            self.land_ack = self.now()
            self.event("land_ack")
            return result

        stack.enter_context(patch.object(client, "send_command_without_return", checked_send))
        stack.enter_context(patch.object(client, "land", observed_land))
        # SDK 会为每个 RC 打印 INFO。保留其他日志和 events.jsonl 中的逐包记录。
        logger = getattr(client, "LOGGER", None)
        if logger is not None:
            def keep_log(record):
                return not (record.levelno == logging.INFO and
                            record.getMessage().startswith("Send command (no response expected): 'rc "))

            logger.addFilter(keep_log)
            stack.callback(logger.removeFilter, keep_log)
        self.telemetry = Telemetry(client, self.now)
        self.telemetry.thread.start()
        # 单独刷新终端，避免终端输出阻塞 RC 发送、松键归零或遥测采样。
        display = threading.Thread(target=self.display_telemetry, name="tello-display", daemon=True)
        display.start()
        stack.callback(display.join, timeout=.5)

    def display_telemetry(self):
        last = -1
        while not self.telemetry.done.wait(.2):
            if not self.telemetry.samples:
                continue
            stamp, state = self.telemetry.samples[-1]
            rc = self.rc[-1][1] if self.rc else None
            if stamp <= last or (rc in (None, ZERO) and stamp - last < 1):
                continue
            last = stamp
            fields = "  ".join(f"{k}={state[k] if state[k] is not None else '--'}"
                               for k in ("vgx", "vgy", "pitch", "roll", "h", "yaw"))
            command = "rc " + " ".join(map(str, rc)) if rc is not None else "尚未发送 RC"
            log(f"[{stamp:5.1f}s] {command}  {fields}", flush=True)

    def preflight(self):
        import numpy as np

        self.phase("地面遥测与图传")
        first = self.platform.get_rgb()
        start = self.now()
        waits = []
        frame = first
        contrast = 0
        while self.now() - start < GROUND_S:
            before = self.now()
            frame = self.platform.get_rgb()
            waits.append(self.now() - before)
            require(frame.ndim == 3 and frame.shape[2] == 3 and frame.shape == first.shape
                    and frame.dtype == np.uint8 and frame.size > 0, "图像形状或类型异常")
            # 均匀黑帧或纯色占位图不能证明相机可用。静态有纹理画面可以通过。
            span = int(np.ptp(frame[::4, ::4], axis=(0, 1)).max())
            contrast = max(contrast, span)
            self.event("frame", wait_s=waits[-1], channel_range=span)
        end = self.now()
        samples, gap = self.telemetry.recent(start, end)
        battery = min(s["bat"] for s in samples)
        self.ground_h = median(s["h"] for s in samples)
        metrics = dict(duration_s=end - start, state_updates=len(samples), max_gap_s=gap,
                       state_hz=len(samples) / (end - start), battery_pct=battery,
                       ground_h_cm=self.ground_h, max_channel_range=contrast,
                       frame_count=len(waits), shape=list(frame.shape),
                       frame_hz=len(waits) / (end - start), frame_wait_p50_s=median(waits),
                       frame_wait_p95_s=float(np.percentile(waits, 95)), frame_wait_max_s=max(waits))
        self.report["ground"] = metrics
        log(f"电量最低 {battery}%  状态 {metrics['state_hz']:.1f} Hz  "
              f"取帧 {metrics['frame_hz']:.1f} Hz  {frame.shape}", flush=True)
        require(contrast >= 8, "图像持续近乎纯色，请移开遮挡，朝向有纹理的场景")
        require(metrics["state_hz"] >= LIMITS["min_state_hz"], "状态更新频率太低")
        require(metrics["frame_hz"] >= LIMITS["min_frame_hz"] and
                max(waits) <= LIMITS["max_frame_wait_s"], "图传过慢或停顿过长")
        if self.case != "ground":
            require(battery >= LIMITS["start_battery_pct"], "起飞电量不足")
            require(all(abs(s["h"]) <= LIMITS["landing_cm"] for s in samples), "地面高度异常")
            self.flight_start = end - .5
            self.phase("即将起飞，3 秒内可按 Ctrl+C 取消")
            self.wait(COUNTDOWN_S, airborne=False)
            latest, _ = self.telemetry.recent(end)
            require(all(s["bat"] >= LIMITS["start_battery_pct"] and
                        abs(s["h"]) <= LIMITS["landing_cm"] for s in latest), "起飞前状态异常")

    def guard(self, airborne=True):
        require(self.io_failure is None, self.io_failure)
        require(self.land_started is None, "已触发降落，停止测试")
        samples, _ = self.telemetry.recent(self.flight_start)
        require(min(s["bat"] for s in samples) >= LIMITS["abort_battery_pct"], "飞行电量过低")
        if airborne:
            h = samples[-1]["h"] - self.ground_h
            low, high = LIMITS["min_height_cm"], LIMITS["max_height_cm"]
            require(low <= h <= high, f"离地高度 {h:.1f} cm 超出 {low}～{high} cm 范围")
        return samples[-1]

    def read_key(self, timeout=0.0, *, busy=False, timed=False):
        if self.keys is None:
            return None
        key = self.keys.read(timeout)
        if key == "gui_stall":
            self.event("gui_stall", gap_s=getattr(self.keys, "stall_gap_s", None))
            # 起飞前取消。空中只中断动作，不把卡顿当成按键重置空闲期限。
            if not self.attempted:
                raise CheckFailed("控制窗口卡顿，已取消起飞")
            if busy and self.report.get("takeoff_height_cm") is not None:
                raise HoverRequested
            return None
        if key == "x":
            # 空闲、运动中和超时测试都从这里接收退出信号，记录最初的触发来源。
            info = getattr(self.keys, "exit_info", None) or {"reason": "exit_requested"}
            self.report["control_exit"] = info
            self.event("control_exit", **info)
            return key
        if key == " " and not timed:
            return key
        if not busy and not timed and (key in KEYS or key in ("p", "t", "k")):
            return key
        return None

    def busy_key(self):
        key = self.read_key(busy=True)
        if key == "x":
            raise LandRequested
        if key == " ":
            if self.allowed is not None or self.report.get("takeoff_height_cm") is not None:
                raise HoverRequested
            raise LandRequested

    def wait(self, seconds, airborne=True):
        end = self.now() + seconds
        while self.now() < end:
            time.sleep(min(.05, max(0, end - self.now())))
            self.guard(airborne)
            self.busy_key()

    def pose(self, *, for_takeoff=False):
        samples, _ = self.telemetry.recent(self.now() - .6)
        if for_takeoff:
            # 地面和空中样本各占一半时，中位数可能落在半空，导致后续误报悬停漂移。
            low, high = LIMITS["min_height_cm"], LIMITS["max_height_cm"]
            airborne = sum(low <= s["h"] - self.ground_h <= high for s in samples)
            if len(samples) < 3 or airborne <= len(samples) // 2:
                return None
        require(len(samples) >= 3, "稳定窗口内遥测样本太少")
        first = samples[0]["yaw"]
        return (median(s["h"] for s in samples),
                first + median(angle_delta(s["yaw"], first) for s in samples))

    def check_air_frame(self):
        import numpy as np

        # 只在保活窗口之外调用，get_rgb() 会重置平台的上层活动时间。
        self.guard()
        started = self.now()
        frame = self.platform.get_rgb()
        elapsed = self.now() - started
        self.event("air_frame", wait_s=elapsed, shape=list(frame.shape))
        require(list(frame.shape) == self.report["ground"]["shape"] and frame.dtype == np.uint8
                and elapsed <= LIMITS["max_frame_wait_s"], "空中取帧格式或耗时异常")
        self.guard()

    def wait_for_takeoff(self):
        """收到应答就检查已有遥测，仅在样本不足或高度尚未达标时重试。"""
        low, high = LIMITS["min_height_cm"], LIMITS["max_height_cm"]
        start = self.now()
        while True:
            self.busy_key()
            latest = self.guard(airborne=False)["h"] - self.ground_h
            elapsed = self.now() - start
            require(-LIMITS["landing_cm"] <= latest <= high,
                    f"起飞高度异常 {latest:.1f} cm，允许离地范围 {low}～{high} cm")
            pose = self.pose(for_takeoff=True)
            detail = f"最新 {latest:.1f} cm，允许 {low}～{high} cm，离地样本不足"
            if pose is not None:
                h, yaw = pose
                height = h - self.ground_h
                detail = f"离地高度中位数 {height:.1f} cm，最新 {latest:.1f} cm，允许 {low}～{high} cm"
                if low <= height <= high and latest >= low:
                    log(detail, flush=True)
                    return h, yaw
            require(elapsed < TAKEOFF_WAIT_S, f"起飞等待超时，{detail}")
            time.sleep(min(.05, TAKEOFF_WAIT_S - elapsed))

    def fly(self):
        if self.keys:
            self.keys.status = "Taking off - wait for Ready"
        self.phase("原生起飞")
        self.attempted = True
        self.platform.takeoff()
        self.event("takeoff_ack")
        h, yaw = self.wait_for_takeoff()
        self.report["takeoff_height_cm"] = h - self.ground_h
        self.check_air_frame()
        if self.keys:
            log(MENU, flush=True)
        while True:
            key = self.idle(h, yaw)
            if key in (None, "x"):
                return
            self.event("key", key=key)
            if key == "t":
                self.idle(*self.pose(), timed=True)
                return
            if key in (" ", "k"):
                h, yaw = self.pose()
                continue
            try:
                if key == "p":
                    legs = []
                    for name in SQUARE:
                        self.busy_key()
                        legs.append(self.move(name))
                    self.rc_checks["square"] = "PASS"
                    if "NO_RESPONSE" in legs:
                        self.update_motion_check("square", "NO_RESPONSE")
                    else:
                        status = "PASS" if all(leg == "PASS" for leg in legs) else "INCONCLUSIVE"
                        self.update_motion_check("square", status)
                else:
                    self.hold(key)
            except HoverRequested:
                self.event("cancel_motion", key=key)
                self.platform.hover()
                log("已中断，返回悬停。")
            state = self.guard()
            h, yaw = state["h"], state["yaw"]

    def neutral(self):
        offset = len(self.rc)
        self.platform.hover()
        require(len(self.rc) > offset and self.rc[-1][1] == ZERO, "悬停未发送零 RC")
        return self.rc[-1][0]

    def idle(self, h, yaw, timed=False):
        if timed:
            self.phase("8 秒空闲超时测试，随后降落。按 X 可提前降落")
        else:
            self.phase("可按键，空闲时观察保活" if self.keys else "悬停观察 5 秒")
        # 在同一把条件锁下重置活动时间和超时，确保保活线程看到一致的期限。
        with self.platform._cv:
            start = self.neutral()
            if timed:
                self.platform.idle_timeout = TIMEOUT_S
            deadline = self.platform.idle_timeout
            offset, first = len(self.rc), len(self.heartbeats)
        if self.keys:
            if timed:
                self.keys.status = "Timeout test - landing in 8s"
            else:
                self.keys.arm()
        last_display = -1
        window = dict(start_s=start, timeout_s=deadline, hover=False, keepalive=False)
        self.report["idle_windows"].append(window)
        while True:
            if self.land_started is not None:
                self.validate_timeout(start, deadline, offset)
                return
            state = self.guard()
            now = self.now()
            elapsed = now - start
            window["seconds"] = elapsed
            require(elapsed <= deadline + 1, "已超出空闲期限，未触发降落")
            if not timed and not window["keepalive"]:
                if not window["hover"] and elapsed >= HOVER_S:
                    self.check_hold(window, h, yaw, now, "hover")
                    if not self.keys:
                        return
                if elapsed >= KEEPALIVE_S:
                    beats = self.heartbeats[first:]
                    window["heartbeat_intervals_s"] = score_keepalive(beats, start, now)
                    self.check_hold(window, h, yaw, now, "keepalive")
            if self.keys:
                if int(elapsed) % 5 == 0 and last_display != int(elapsed):
                    last_display = int(elapsed)
                    log(f"空闲 {elapsed:.0f}s  后台归零 {len(self.heartbeats)-first} 次  "
                        f"高度 {state['h'] - self.ground_h:.0f} cm  电量 {state['bat']}%", flush=True)
                if not timed:
                    self.keys.status = f"Ready   {state['bat']}%   Idle {elapsed:.0f}s   HB {len(self.heartbeats)-first}"
                key = self.read_key(.04, timed=timed)
                if key is not None:
                    return key
            else:
                time.sleep(.04)

    def check_hold(self, window, h, yaw, end, name):
        states, _ = self.telemetry.recent(window["start_s"], end)
        dh = max(abs(s["h"] - h) for s in states)
        dyaw = max(abs(angle_delta(s["yaw"], yaw)) for s in states)
        self.event("measurement", name=name, max_h_drift_cm=dh, max_yaw_drift_deg=dyaw)
        require(all(LIMITS["min_height_cm"] <= s["h"] - self.ground_h <= LIMITS["max_height_cm"]
                    for s in states), "观察期间未持续离地")
        require(dh <= LIMITS["hover_height_drift_cm"] and dyaw <= LIMITS["hover_yaw_drift_deg"],
                "悬停高度或航向漂移超过阈值")
        window[name] = True
        self.checks[name] = "PASS"
        log(f"{name} PASS  最大高度偏差 {dh:.0f} cm  最大航向偏差 {dyaw:.1f}°", flush=True)

    def validate_timeout(self, start, deadline, offset):
        elapsed = self.land_started - start
        self.report["idle_land_s"] = elapsed
        require(isinstance(self.platform._fault, TimeoutError) and abs(elapsed - deadline) <= .6,
                "非预期降落或空闲超时时间异常")
        require(len(self.rc) > offset and self.rc[-1][1] == ZERO, "自动降落前没有归零")
        # 最后一条是降落前的主动归零，不计入保活。
        self.report["timeout_intervals_s"] = score_idle(self.rc[offset:-1], start, self.land_started)
        self.checks["timeout"] = "PASS"

    def update_motion_check(self, name, status):
        # 重复按同一键时，短按不覆盖有效观测，后续成功也不掩盖无响应。
        priority = ("NOT_RUN", "INCONCLUSIVE", "PASS", "NO_RESPONSE")
        if priority.index(status) > priority.index(self.checks[name]):
            self.checks[name] = status

    def record_motion(self, step, trace, metrics):
        name = step["name"]
        response = score_response(name, self.telemetry.samples, trace[0][0], trace[-1][0])
        rc_status = "PASS" if metrics else "TOO_SHORT"
        step.update(rc_status=rc_status, response=response, **metrics)
        self.report["steps"].append(step)
        self.event("measurement", name=name, duration_s=step["duration_s"],
                   rc_status=rc_status, response=response)
        if metrics or name not in self.rc_checks:
            self.rc_checks[name] = rc_status
        status = "PASS" if response["status"] == "OBSERVED" else response["status"]
        if not metrics:
            status = "INCONCLUSIVE"
        self.update_motion_check(name, status)
        rate = f"{metrics['rc_hz']:.1f} Hz" if metrics else "时间过短"
        log(f"{name} {step['duration_s']:.2f}s  已归零  发包 {rc_status} ({rate})  "
            f"运动响应 {response['status']}  {response['reason']} ({response['samples']} 帧)",
            flush=True)
        return status

    def hold(self, key):
        """按住期间连续发送同一动作，每次发包前检查松键、失焦和退出。"""
        from sim.platform.sim_types import VelCmd

        if not self.keys.holding(key):
            return
        name = KEYS[key]
        flu, expected = MOVES[name]
        state = self.guard()
        h = state["h"] - self.ground_h
        if (key == "f" and h < 75) or (key == "r" and h >= 140):
            log("高度不足以下降或已接近上限，保持悬停。")
            return
        self.keys.status = f"Holding {key.upper()} - {name}"
        self.phase(f"按住 {key.upper()} 执行 {name}，松开悬停")
        # 单次调用避免每秒归零脉冲。另设上限以防系统丢失松键事件。
        limit = self.platform.idle_timeout
        start, offset = self.now(), len(self.rc)
        self.manual_key = key
        self.allowed = (expected, start + limit + .05)
        self.event("motion", name=name, flu=flu, expected_rc=expected, mode="hold")
        try:
            self.platform.move_by_vel(VelCmd(*flu, duration_s=limit))
        except Released:
            pass
        finally:
            self.manual_key = self.allowed = None
        trace = self.rc[offset:]
        require(trace and trace[-1][1] == ZERO, "松键后没有归零")
        if len(trace) == 1:
            return
        first, zero = trace[0][0], trace[-1][0]
        seconds = zero - first
        released = getattr(self.keys, "released_at", None)
        delay = None if released is None else zero - (released - self.origin)
        require(delay is None or delay <= LIMITS["max_zero_delay_s"], "松键至归零延迟过大")
        step = dict(name=name, start_s=first, duration_s=seconds, expected_rc=expected,
                    release_to_zero_s=delay, packets=len(trace) - 1, mode="hold")
        metrics = score_move(trace, expected, first, seconds) if seconds >= .25 else {}
        self.record_motion(step, trace, metrics)

    def move(self, name):
        from sim.platform.sim_types import VelCmd

        self.keys.status = f"Square - {name}  /  Space to stop"
        self.phase(f"单轴动作 {name}，1 秒")
        self.guard()
        h, yaw = self.pose()
        if name == "down":
            require(h - self.ground_h >= 75, "高度不足以单独测试下降")
        flu, expected = SQUARE_MOVES[name]
        cmd = VelCmd(*flu, duration_s=1.0)
        offset = len(self.rc)
        start = self.now()
        self.allowed = (expected, start + cmd.duration_s + .05)
        self.event("motion", name=name, flu=flu, expected_rc=expected)
        try:
            self.platform.move_by_vel(cmd)
        finally:
            self.allowed = None
        elapsed = self.now() - start
        self.event("motion_return", name=name, duration_s=elapsed)
        require(abs(elapsed - cmd.duration_s) <= .15, "阻塞动作返回时间超出容差")
        trace = self.rc[offset:]
        metrics = score_move(trace, expected, start, cmd.duration_s)
        self.wait(SETTLE_S)
        after_h, after_yaw = self.pose()
        dh = after_h - h
        dyaw = angle_delta(after_yaw, yaw)
        step = dict(name=name, start_s=start, duration_s=elapsed, expected_rc=expected,
                    mode="square", delta_h_cm=dh, delta_sdk_yaw_deg=dyaw)
        log(f"Δh {dh:+.0f} cm  Δyaw(SDK) {dyaw:+.1f}°")
        if flu[2]:
            require(dh * flu[2] > 0 and abs(dh) >= 5, "高度变化方向错误或不明显")
        if flu[3]:
            # 普通 Tello 的 yaw 正方向需用外部参照核实，仅检查遥测是否显示转动。
            require(abs(dyaw) >= 5, "偏航变化不明显")
        else:
            require(abs(dyaw) <= 12, "非偏航动作出现明显航向偏移")
        require(abs(dh) <= (50 if flu[2] else 25), "动作高度变化过大")
        self.check_air_frame()
        status = self.record_motion(step, trace, metrics)
        self.busy_key()
        return status

    def finish_flight(self):
        if not self.attempted:
            return
        if self.keys:
            self.keys.status = "Landing - check motors"
        self.platform.land()
        require(self.land_ack is not None, "未观察到 SDK 降落成功应答，需现场确认")
        # 落地应答后再等一段时间，不能把 ACK 或单个低高度包当成落地证明。
        time.sleep(LAND_CHECK_S)
        states, gap = self.telemetry.recent(self.land_ack)
        low = [s["h"] - self.ground_h for s in states[-4:]]
        self.report["landing"] = dict(ack_s=self.land_ack, last_heights_cm=low,
                                      last_roll_deg=states[-1].get("roll"), max_state_gap_s=gap)
        require(len(low) == 4 and max(map(abs, low)) <= LIMITS["landing_cm"], "落地后未取得连续近地证据")
        log("收到降落应答及连续近地遥测。请现场确认飞机已落地、桨叶已停。")

    def close_telemetry(self):
        if self.telemetry is not None:
            if self.telemetry.thread.is_alive():
                self.telemetry.close()
            if self.telemetry.error is not None:
                raise self.telemetry.error

    def stop(self):
        worker = getattr(self.platform, "_worker", None)
        self.platform.stop()
        self.platform.stop()  # 验证幂等性
        require(worker is None or not worker.is_alive(), "停止后保活线程仍在运行")
        self.event("stop_return")

    def cleanup(self, phase, action):
        self.report["phase"] = phase
        try:
            action()
        except (Exception, KeyboardInterrupt) as exc:
            self.fail(exc)

    def run(self):
        # 即使某一步失败，后续清理仍要执行。降落期间保留遥测和 SDK 观测钩子。
        with ExitStack() as hooks, ExitStack() as actions:
            actions.callback(self.cleanup, "释放平台资源", self.stop)
            actions.callback(self.cleanup, "停止采样", self.close_telemetry)
            actions.callback(self.cleanup, "降落及近地检查", self.finish_flight)
            try:
                self.phase("连接 Tello、状态流与视频")
                self.platform.connect()
                self.observe(hooks)
                self.preflight()
                if self.case != "ground":
                    self.busy_key()
                    self.fly()
            except LandRequested:
                self.event("operator_land")
            except (Exception, KeyboardInterrupt) as exc:
                self.fail(exc)
        if self.io_failure is not None and not self.errors:
            self.fail(CheckFailed(self.io_failure))
        self.report["completed"] = not self.errors
        partial = any(status != "PASS" for status in self.checks.values())
        self.report["automated"] = "FAIL" if self.errors else ("PARTIAL" if partial else "PASS")
        self.report["phase"] = "结束"
        self.write_report()
        if self.errors and self.attempted:
            log("本次未通过。请现场确认飞机和电机状态，排查前不要继续飞行。")
        if self.rc_checks:
            log("本地发包通过", [k for k, v in self.rc_checks.items() if v == "PASS"])
            log("遥测未观察到持续响应", [k for k, v in self.checks.items() if v == "NO_RESPONSE"])
            log("运动响应证据不足", [k for k, v in self.checks.items() if v == "INCONCLUSIVE"])
        if self.checks:
            log("综合通过项目", [k for k, v in self.checks.items() if v == "PASS"])
            log("未通过或未完成", [k for k, v in self.checks.items() if v != "PASS"])
        log(f"本项目自动检查 {self.report['automated']}  报告目录 {self.output}")
        return 1 if self.errors else 0

    def write_report(self):
        data = self.telemetry.samples if self.telemetry else []
        with (self.output / "telemetry.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=("t_s", *FIELDS))
            writer.writeheader()
            for t, state in data:
                writer.writerow(dict(t_s=t, **state))
        with (self.output / "events.jsonl").open("w", encoding="utf-8") as f:
            for e in self.events:
                log(json.dumps(e, ensure_ascii=False), file=f)
        (self.output / "report.json").write_text(
            json.dumps(self.report, indent=2, ensure_ascii=False), encoding="utf-8")


# 键盘与窗口。只有 Tk 主线程处理窗口事件，飞行线程在发包前读取按键。
GUI_PAUSE_S = .6
GUI_TIMEOUT = 2.0
BUTTONS = frozenset("pkt")


class Keyboard:
    """只保留一个待处理动作，持续运动需保持按键按下。"""

    def __init__(self):
        self._cv = threading.Condition()
        self._last_tick = time.monotonic()
        self._down = set()
        self._ready = self.focused = self.closed = False
        self._paused = self._stalled = False
        self._pending = self._active = None
        self.released_at = self.exit_info = self.stall_gap_s = None
        self.status = "Waiting for focus"

    def tick(self):
        with self._cv:
            # 先检查间隔，避免 UI 比飞行线程先恢复时漏掉卡顿。
            now = time.monotonic()
            if self.focused:
                self._check_window(now)
            self._last_tick = now
            self._stalled = False

    def _release(self):
        if self._active is not None:
            self.released_at = time.monotonic()
            self._active = None

    def close(self, reason="window_close", **details):
        with self._cv:
            if not self.closed:
                self.exit_info = dict(reason=reason, **details)
                self._release()
                self.closed = True
                self._cv.notify_all()

    def focus(self, focused):
        with self._cv:
            if self.focused and not focused:
                self._down.clear()
                self._release()
                self._ready = False
                self._paused = True
                self._pending = " "
                self._cv.notify_all()
            self.focused = focused

    def arm(self):
        with self._cv:
            self._release()
            self._ready = True
            self.status = "Ready"

    def press(self, key):
        with self._cv:
            if key in ("x", "escape"):
                self.close("key_" + key)
                return
            if self.closed or not self.focused or key in self._down:
                return
            if key not in KEYS and key not in BUTTONS and key != " ":
                return
            # 忙时按下的键也要等松开后才能再次触发。
            self._down.add(key)
            if key == " ":
                self._release()
                self._paused = False
            elif self._paused or self._stalled or not self._ready or self._pending is not None:
                return
            elif key in KEYS:
                self._active = key
                self.released_at = None
            self._pending = key
            self._ready = False
            self._cv.notify_all()

    def release(self, key):
        with self._cv:
            self._down.discard(key)
            if self._active == key:
                self._release()
            self._cv.notify_all()

    def _check_window(self, now):
        gap = now - self._last_tick
        if gap >= GUI_TIMEOUT:
            self.close("gui_timeout", gap_s=gap, limit_s=GUI_TIMEOUT)
        elif gap >= GUI_PAUSE_S and not (self._paused or self._stalled or self.closed):
            self.stall_gap_s = gap
            self._stalled = True
            self._release()
            # 覆盖排队的操作。恢复刷新后只能接受新按键，失焦仍需空格解锁。
            if self._pending is not None:
                self._ready = True
            self._pending = "gui_stall"
            self._cv.notify_all()

    def holding(self, key):
        with self._cv:
            self._check_window(time.monotonic())
            return not self.closed and self.focused and self._active == key

    def read(self, timeout=0.0):
        with self._cv:
            self._check_window(time.monotonic())
            if not self.closed and self._pending is None and timeout > 0:
                self._cv.wait(timeout)
                self._check_window(time.monotonic())
            if self.closed:
                return "x"
            key, self._pending = self._pending, None
            return key

    def display(self):
        with self._cv:
            if self.closed:
                return "", "Stopping..."
            if self._paused:
                return "", "Paused - focus here and press Space"
            if self._stalled:
                return "", "Waiting for window refresh"
            hot = next((k for k in self._down if k not in KEYS), "")
            return self._active or hot, self.status


def bind_keys(root, keys):
    """按物理键码配对，合并 X11 自动重复产生的同刻 Release/Press 对。"""
    deferred, pressed = {}, {}

    def release(event):
        code = event.keycode
        if code not in pressed or code in deferred:
            return

        def finish():
            deferred.pop(code, None)
            keys.release(pressed.pop(code))

        deferred[code] = (event.time, root.after_idle(finish))

    def press(event):
        code = event.keycode
        pending = deferred.pop(code, None)
        if pending:
            stamp, callback = pending
            root.after_cancel(callback)
            if stamp == event.time:
                return
            keys.release(pressed.pop(code))
        if code in pressed:
            return
        key = event.keysym.lower()
        if key == "c" and event.state & 4:
            keys.close("ctrl_c")
        else:
            pressed[code] = " " if key == "space" else key
            keys.press(pressed[code])

    def lose_focus(event):
        for _, callback in deferred.values():
            root.after_cancel(callback)
        deferred.clear()
        pressed.clear()
        keys.focus(False)

    root.bind("<KeyPress>", press)
    root.bind("<KeyRelease>", release)
    root.bind("<FocusIn>", lambda event: keys.focus(True))
    root.bind("<FocusOut>", lose_focus)
    root.protocol("WM_DELETE_WINDOW", keys.close)


class Panel:
    """实飞与离线自测共用同一份键位和状态显示。"""

    def __init__(self, root, live):
        import tkinter as tk

        mode = "LIVE FLIGHT" if live else "OFFLINE TEST"
        self.accent = "#ff846f" if live else "#62e4c1"
        root.title("Tello | " + mode)
        root.resizable(False, False)
        self.canvas = tk.Canvas(root, width=620, height=456, bg="#101925",
                                highlightthickness=0, takefocus=False)
        self.canvas.pack()
        self._state = (None, "", None)
        self._tiles = {}
        self._text(24, 33, "Tello controls", 23)
        self._text(450, 33, mode, 16, self.accent)
        self.canvas.create_rectangle(24, 63, 596, 127, fill="#1a293b", outline="")
        self._focus = self._text(40, 84, "", 13)
        self._status = self._text(140, 84, "", 15)
        self._hint = self._text(40, 108, "", 13, "#a7bbcf")
        self._text(24, 153, "HOLD TO MOVE", 12, "#a7bbcf")
        for i, key in enumerate("warqsdfe"):
            self._tile(key, KEYS[key].replace("-", " ").title(),
                       24 + i % 4 * 146, 173 + i // 4 * 58, 134)
        self._text(24, 305, "TAP ONCE", 12, "#a7bbcf")
        self._tile("p", "Square", 24, 325, 184)
        self._tile("k", "Restart idle timer", 218, 325, 184)
        self._tile("t", "Land if idle 8s", 412, 325, 184)
        self._tile(" ", "Stop + hover", 24, 385, 280, "SPACE")
        self._tile("x", "Land + exit" if live else "Exit test", 316, 385, 280, "X / ESC")
        self.refresh(False, "", "Waiting for focus")

    def _text(self, x, y, text, size, color="#f2f6fb"):
        return self.canvas.create_text(x, y, text=text, anchor="w", fill=color,
                                       font=("DejaVu Sans", -size, "bold"))

    def _tile(self, key, action, x, y, width, label=None):
        bg = self.canvas.create_rectangle(x, y, x + width, y + 48, fill="#253348", outline="")
        color = "#ff846f" if key == "x" else "#62e4c1"
        cap = self._text(x + 12, y + 24, label or key.upper(), 14, color)
        text = self._text(x + (88 if label else 38), y + 24, action, 13)
        self._tiles[key] = bg, cap, text, color

    def refresh(self, focused, held, status):
        previous_focus, previous_key, previous_status = self._state
        held = held if focused else ""
        update = self.canvas.itemconfigure
        if focused != previous_focus:
            update(self._focus, text="KEYS ON" if focused else "KEYS OFF",
                   fill="#62e4c1" if focused else "#ffcb78")
            update(self._hint, text="Release to hover. Losing focus stops motion." if focused
                   else "Focus this window to enable controls.")
        if held != previous_key:
            for key in (previous_key, held):
                if key in self._tiles:
                    bg, cap, text, color = self._tiles[key]
                    update(bg, fill=color if key == held else "#253348")
                    update(cap, fill="#101925" if key == held else color)
                    update(text, fill="#101925" if key == held else "#f2f6fb")
        if status != previous_status:
            update(self._status, text=status)
        self._state = focused, held, status


def run_window(action, *, live):
    """Tk 在主线程运行。首次获得焦点后才允许工作线程启动。"""
    try:
        import tkinter as tk
    except ImportError as exc:
        raise RuntimeError("键盘控制需要 Python Tk 支持") from exc
    try:
        root = tk.Tk()
    except tk.TclError as exc:
        raise RuntimeError("无法打开控制窗口，请检查 WSLg 或图形显示环境") from exc

    keys = Keyboard()
    result = []

    def run():
        result.append(action(keys))

    worker = threading.Thread(target=run, name="tello-session")
    started = False

    def update():
        nonlocal started
        keys.tick()
        if not started and keys.focused and not keys.closed:
            keys.status = "Preflight" if live else "Keyboard test"
            worker.start()
            started = True
        if (not started and keys.closed) or (started and not worker.is_alive()):
            root.quit()
            return
        held, status = keys.display()
        panel.refresh(keys.focused, held, status)
        root.after(20, update)

    def callback_error(exc_type, exc, tb):
        keys.close("gui_error")
        root.quit()
        if exc_type is not KeyboardInterrupt:
            sys.excepthook(exc_type, exc, tb)

    try:
        panel = Panel(root, live)
        bind_keys(root, keys)
        root.report_callback_exception = callback_error
        root.after(20, update)
        root.mainloop()
    except KeyboardInterrupt:
        keys.close("ctrl_c")
    finally:
        keys.close("window_exit")
        if started:
            worker.join()
        root.destroy()
    return result[0] if result else 1


def preview(keys):
    """只测试窗口输入，不创建平台或连接无人机。"""
    keys.arm()
    while True:
        key = keys.read(.04)
        if key == "x":
            return 0
        if key is None:
            continue
        if key == "gui_stall":
            log("窗口卡顿，已暂停。窗口恢复后可直接重新按键。")
        elif key in KEYS:
            keys.status = f"Holding {key.upper()} - release to stop"
            log("按下", key.upper(), flush=True)
            while keys.holding(key):
                time.sleep(.01)
            log("松开", key.upper(), "停止", flush=True)
        else:
            log("点按", "空格" if key == " " else key.upper(), flush=True)
        keys.arm()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--takeoff", action="store_true", help="真实起飞，默认悬停 5 秒后降落")
    parser.add_argument("--interactive", action="store_true", help="配合 --takeoff，打开按压控制窗口")
    parser.add_argument("--keyboard-test", action="store_true", help="离线检查按键和窗口，不连接飞机")
    args = parser.parse_args(argv)
    if args.keyboard_test:
        if args.takeoff or args.interactive:
            parser.error("--keyboard-test 不能与飞行参数一起使用")
        try:
            return run_window(preview, live=False)
        except RuntimeError as exc:
            parser.error(str(exc))
    if args.interactive and not args.takeoff:
        parser.error("--interactive 必须配合 --takeoff，未连接飞机")
    case = "interactive" if args.interactive else ("hover" if args.takeoff else "ground")
    try:
        sdk = metadata.version("djitellopy")
    except metadata.PackageNotFoundError:
        parser.error("缺少 DJITelloPy。请在 Tello 环境安装 djitellopy==2.5.0")
    if sdk != "2.5.0":
        parser.error(f"当前 DJITelloPy {sdk}，遥测观测方法针对 2.5.0，请使用匹配版本")
    # 直接运行脚本时从项目根目录加载平台。帮助和离线键盘检查无需 SDK。
    if not __package__:
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from sim.platform.tello_platform import TelloPlatform

    if args.takeoff:
        log("警告：本次将真实起飞。确保场地开阔、地面纹理清晰、光照均匀、已装桨叶保护罩。")
        log("与人员保持距离。飞行中按一次 Ctrl+C 中断并尝试降落，不会切断电机。")
        if not sys.stdin.isatty():
            parser.error("飞行需要交互终端，拒绝管道输入")
        if args.interactive:
            log("控制窗口获得焦点后开始地面检查，通过后倒计时 3 秒自动起飞。")
            log(MENU)
        else:
            log("起飞后悬停 5 秒再降落。")
            try:
                if input("确认测试区已清空，输入 TAKEOFF hover 继续：").strip() != "TAKEOFF hover":
                    return 2
            except (EOFError, KeyboardInterrupt):
                return 2
    output = OUTPUT / datetime.now().strftime(f"%Y%m%d-%H%M%S-%f-{case}")
    config = dict(frame_timeout_s=1.5, idle_timeout_s=60)

    def session(keys):
        output.mkdir(parents=True, exist_ok=False)
        test = Trial(TelloPlatform(config), case, output, keys=keys)
        test.report.update(djitellopy=sdk, config=config,
                           notes="rc_checks 只检查本地发包，steps 中的 response 记录遥测响应。实际位移和方向未测量。")
        return test.run()

    try:
        if not args.interactive:
            return session(None)
        return run_window(session, live=True)
    except (OSError, ValueError, RuntimeError) as exc:
        log(f"窗口或文件错误 {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
