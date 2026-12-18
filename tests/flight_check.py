"""AirSimPlatform 飞行检查（需要先启动 PX4 和 UE4，飞机会真的起飞和移动）。

检查四件事：
  1. 起飞后能否稳稳停住
  2. 前进 / 后退 / 左移 / 右移，实际走的距离和要求的差多少
  3. 左转 / 右转 90°，实际转了多少度
  4. 一串指令能否按顺序飞完（走一个正方形，回到起点附近）

运行（在 vln-dev 根目录）：
    python tests/flight_check.py -v

文件名不以 test 开头，所以 `unittest discover` 不会误收集它。
一次起飞，所有检查依次完成，最后自动降落。
"""
import math
import time
import unittest

import airsim

from sim.platform.airsim_platform import AirSimPlatform
from sim.platform.sim_types import VelCmd

CFG = dict(
    airsim_ip="127.0.0.1",
    airsim_port=41451,
    vehicle_name="BaseDrone",
    camera_name="front_camera",
    takeoff_altitude=3.0,
)

# ---- 容差（经验值，按飞控实际表现调整）----
HOVER_SECONDS = 5
HOVER_DRIFT_M = 0.5        # 悬停期间允许的水平漂移
HOVER_ALT_M = 0.3          # 悬停期间允许的高度变化
HOVER_YAW_DEG = 3.0        # 悬停期间允许的航向变化
DIST_TOL_M = 0.7           # 距离误差：速度指令从静止起步会有加减速，不会正好等于 v×t
ANGLE_TOL_DEG = 8.0        # 转角误差
DRIFT_TOL = 0.3            # 运动后，允许的侧向漂移误差
SEQ_TOL_M = 1.0            # 连续指令：每段结束位置的误差（误差会累积，所以放宽）

YAW_FIELD = "yaw_angle" if "yaw_angle" in VelCmd.__dataclass_fields__ else "yaw_rate"


def cmd(vx=0.0, vy=0.0, vz=0.0, yaw=0.0, duration_s=1.0):
    """FLU：vx 前、vy 左、vz 上；yaw>0 左转。duration_s=1 时 yaw 就是"本步转多少度"。"""
    return VelCmd(vx=vx, vy=vy, vz=vz, duration_s=duration_s, **{YAW_FIELD: yaw})


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


class FlightCheck(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.p = AirSimPlatform(CFG)
        cls.p.connect()
        cls.addClassCleanup(cls.p.stop)           # 不管测试成败，最后都降落
        print("\n>>> 起飞")
        cls.p.takeoff()
        cls._settle(2)                            # 起飞后先稳一稳

    # ---------- 工具 ----------
    @classmethod
    def _pose(cls):
        """(北, 东, 下, 航向°)，航向顺时针为正。"""
        pose = cls.p.client.simGetVehiclePose(vehicle_name=CFG["vehicle_name"])
        _, _, yaw = airsim.to_eularian_angles(pose.orientation)
        pos = pose.position
        return pos.x_val, pos.y_val, pos.z_val, math.degrees(yaw)

    @classmethod
    def _settle(cls, seconds=1):
        for _ in range(seconds):
            cls.p.move_by_vel(cmd(duration_s=1.0))

    @staticmethod
    def _local(p0, p1):
        """以 p0 的机头方向为参照，p1 相对 p0 的 (前, 左, 上)。"""
        dn, de, dd = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
        yaw = math.radians(p0[3])
        fwd = math.cos(yaw) * dn + math.sin(yaw) * de
        left = math.sin(yaw) * dn - math.cos(yaw) * de
        return fwd, left, -dd

    def _fly(self, command):
        """飞一条指令，停稳后返回 (前, 左, 上, 左转了多少度)。"""
        p0 = self._pose()
        self.p.move_by_vel(command)
        self._settle(1)
        p1 = self._pose()
        fwd, left, up = self._local(p0, p1)
        turned_left = -wrap(p1[3] - p0[3])        # AirSim 航向顺时针为正，所以取负
        return fwd, left, up, turned_left

    # ---------- 1. 悬停 ----------
    def test_1_hover(self):
        print(f"\n>>> 悬停 {HOVER_SECONDS} 秒")
        p0 = self._pose()
        worst = 0.0
        for _ in range(HOVER_SECONDS):
            self.p.move_by_vel(cmd(duration_s=1.0))
            p = self._pose()
            worst = max(worst, math.hypot(p[0] - p0[0], p[1] - p0[1]))
        p1 = self._pose()
        alt = abs(p1[2] - p0[2])
        dyaw = abs(wrap(p1[3] - p0[3]))
        print(f"    最大水平漂移 {worst:.2f}m（限 {HOVER_DRIFT_M}）  "
              f"高度变化 {alt:.2f}m（限 {HOVER_ALT_M}）  航向变化 {dyaw:.1f}°（限 {HOVER_YAW_DEG}）")
        self.assertLess(worst, HOVER_DRIFT_M, "悬停时水平漂移过大")
        self.assertLess(alt, HOVER_ALT_M, "悬停时高度变化过大")
        self.assertLess(dyaw, HOVER_YAW_DEG, "悬停时机头在转")

    # ---------- 2. 四个方向的距离 ----------
    def _check_distance(self, name, command, axis, expected):
        print(f"\n>>> {name} {abs(expected):.1f}m")
        fwd, left, _, turned_left = self._fly(command)
        actual = {"fwd": fwd, "left": left}[axis]
        other = {"fwd": left, "left": fwd}[axis]
        print(f"    期望 {expected:+.2f}m  实际 {actual:+.2f}m  误差 {actual - expected:+.2f}m  "
              f"（垂直方向偏移 {other:+.2f}m），航向变化 {turned_left:+.1f}°）")
        
        self.assertAlmostEqual(actual, expected, delta=DIST_TOL_M, msg=f"{name}距离不对")
        self.assertLess(abs(other), DRIFT_TOL, f"{name}时侧向偏移过大")
        
        # 飞回去，避免越飞越远
        back = cmd(vx=-command.vx, vy=-command.vy, duration_s=command.duration_s)
        self._fly(back)

    def test_2_forward(self):
        self._check_distance("前进", cmd(vx=1.0, duration_s=3.0), "fwd", 3.0)

    def test_3_backward(self):
        self._check_distance("后退", cmd(vx=-1.0, duration_s=3.0), "fwd", -3.0)

    def test_4_left(self):
        self._check_distance("左移", cmd(vy=1.0, duration_s=3.0), "left", 3.0)

    def test_5_right(self):
        self._check_distance("右移", cmd(vy=-1.0, duration_s=3.0), "left", -3.0)

    # ---------- 3. 转角 ----------
    def _check_turn(self, name, step_deg):
        print(f"\n>>> {name} 90°（{abs(step_deg)}°×3 步）")
        p0 = self._pose()
        for _ in range(3):
            self.p.move_by_vel(cmd(yaw=step_deg))
        self._settle(1)
        turned_left = -wrap(self._pose()[3] - p0[3])
        expected = 3 * step_deg
        print(f"    期望左转 {expected:+.1f}°  实际左转 {turned_left:+.1f}°  误差 {turned_left - expected:+.1f}°")
        self.assertAlmostEqual(turned_left, expected, delta=ANGLE_TOL_DEG, msg=f"{name}角度不对")

    def test_6_turn_left(self):
        self._check_turn("左转", +30.0)

    def test_7_turn_right(self):
        self._check_turn("右转", -30.0)

    # ---------- 4. 连续指令 ----------
    def test_8_sequence_square(self):
        print("\n>>> 连续指令：走一个 2m 的正方形（前 → 左 → 后 → 右）")
        legs = [
            ("前进 2m", cmd(vx=1.0, duration_s=2.0), (2.0, 0.0)),
            ("左移 2m", cmd(vy=1.0, duration_s=2.0), (2.0, 2.0)),
            ("后退 2m", cmd(vx=-1.0, duration_s=2.0), (0.0, 2.0)),
            ("右移 2m", cmd(vy=-1.0, duration_s=2.0), (0.0, 0.0)),
        ]
        start = self._pose()
        for name, command, (exp_fwd, exp_left) in legs:
            self.p.move_by_vel(command)
            self._settle(1)
            fwd, left, _ = self._local(start, self._pose())      # 始终以出发时的机头方向为参照
            print(f"    {name}后 位置(前,左) = ({fwd:+.2f}, {left:+.2f})  期望 ({exp_fwd:+.1f}, {exp_left:+.1f})")
            self.assertAlmostEqual(fwd, exp_fwd, delta=SEQ_TOL_M, msg=f"{name}后，前向位置不对")
            self.assertAlmostEqual(left, exp_left, delta=SEQ_TOL_M, msg=f"{name}后，左向位置不对")


if __name__ == "__main__":
    unittest.main()
