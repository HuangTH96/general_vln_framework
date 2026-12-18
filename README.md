# vln-dev

一个把 **仿真平台（AirSim）** 和 **VLN 算法** 解耦的框架，用来快速验证视觉语言导航模型的效果。

算法只需要实现一个 `act(obs) -> PolicyOutput` 接口，不需要知道底层是 AirSim、PX4 还是别的平台；换飞控、换环境时，算法代码不用改。

## 整体结构

```
          ┌────────────── run_episode（sim/runner.py）──────────────┐
          │  取观测  →  policy.act(obs)  →  move_by_vel(cmd)  → 循环  │
          └──────────┬──────────────────────────┬───────────────────┘
                     │                          │
              BasePlatform                  BasePolicy
          （AirSimPlatform）        （StraightForward / 你的 VLN 算法）
                     │
              AirSim Python API
                     │
          UE4 环境（TravelUAV 的 Japanese_Street）
          + SimpleFlight 或 PX4-SITL
```

每个 episode 是严格串行的 stop-and-go 流程：

1. `platform.get_observation()`：从仿真器取一帧 RGB 图像
2. `policy.act(obs)`：算法根据图像和指令输出动作
3. `platform.move_by_vel(cmd)`：执行动作 `cmd.duration_s` 秒（阻塞）
4. 回到第 1 步，直到策略返回 `done=True` 或达到 `max_steps`

episode 结束后（无论正常结束还是异常）都会自动悬停、降落并释放控制权。

## 目录

```
vln-dev/
├── sim/
│   ├── sim_types.py              # 公共数据结构：VelCmd、Observation、PolicyOutput
│   ├── runner.py                 # run_episode：episode 循环 + 日志
│   ├── platform/
│   │   ├── base_platform.py      # 平台抽象接口
│   │   └── airsim_platform.py    # AirSim 实现
│   └── algo/
│       ├── base_policy.py        # 算法抽象接口
│       └── StraightForward.py    # 最简单的示例策略（用来验证整条链路）
├── scripts/
│   ├── launch_sim.sh             # 启动 UE 环境
│   └── demo.py                   # 跑一个 episode 的示例
├── configs/airsim/
│   ├── settings_simpleflight.json   # AirSim 配置：SimpleFlight
│   └── settings_px4.json            # AirSim 配置：PX4-SITL
└── tests/
    ├── README.md
    └── flight_check.py           # 联机飞行检查（需要先启动仿真器）
```

## 约定

### 速度指令（`VelCmd`）

目前，`AirSimPlatform` 只支持 **机体系速度控制**，因此，无论算法实际输出是什么，都应该是 `PolicyOutput` 的一个实例，并且在其中实现方法，用于转换成速度指令 `VelCmd`。

算法层统一使用**机体系 FLU**：

| 字段 | 含义 | 正方向 |
|---|---|---|
| `vx` | 前后速度（m/s） | 前 |
| `vy` | 左右速度（m/s） | 左 |
| `vz` | 上下速度（m/s） | 上 |
| `yaw_rate` | 偏航角速度（deg/s） | 左转 |
| `duration_s` | 执行时长（s），默认 1.0 | — |

AirSim 使用的是 FRD（前/右/下，偏航顺时针为正），转换在 `AirSimPlatform._flu2frd` 里完成，算法层不会接触到 AirSim 的坐标约定。

### 观测（`Observation`）

不同算法的观测不同，都需要继承 `Observation` 类。目前，该类仅包含 RGB图像和时间戳。


### 配置名称要对得上

代码里的 `vehicle_name` 和 `camera_name` 必须和 settings 文件里一致。两份 settings 使用同一套名字，所以切换飞控时 Python 侧不用改：

| 配置项 | 值 |
|---|---|
| 飞机名 | `BaseDrone` |
| 相机名 | `front_camera`（RGB / 深度 / 分割三种图像，640×480，FOV 69°） |

## 环境准备

开发环境：Python 3.8，conda 环境名 `general_vln_dev`。

```bash
conda activate general_vln_dev
pip install numpy pillow airsim
pip install -e .          # 把 sim 装成可编辑包，之后在任何目录都能 import sim
```

依赖说明：

- `airsim` 依赖 `msgpack-rpc-python`。如果创建客户端时出现 `unexpected keyword argument 'pack_encoding'`，说明装到的 `msgpack-rpc-python` 版本太旧，不支持这个参数。本项目开发时使用的是从源码安装的版本，同时 `msgpack` 为 1.0.8、`tornado` 为 4.5.3。
- 运行时出现 `DeprecationWarning: encoding is deprecated` 和退出时的 `ResourceWarning: unclosed socket`，都是第三方库的提示，不影响运行。想屏蔽可以加 `python -W ignore`。
- UE 环境使用 TravelUAV 提供的打包环境，默认路径 `~/traveluav_envs/Japanese_Street`。

## 快速开始

下面的命令都在 `vln-dev` 根目录运行。

### 1. 启动 UE 环境

默认使用 SimpleFlight，不需要 PX4：

```bash
./scripts/launch_sim.sh
```

`launch_sim.sh` 以窗口模式（1280×720）启动环境，可以用环境变量覆盖默认值：

| 变量 | 默认值 | 含义 |
|---|---|---|
| `ENV_DIR` | `~/traveluav_envs/Japanese_Street` | UE 环境目录 |
| `ENV_SH` | `Japanese_Street.sh` | 环境自带的启动脚本 |
| `SETTINGS` | `configs/airsim/settings_simpleflight.json` | AirSim 配置文件（用绝对路径） |

额外参数会原样传给环境，例如 `./scripts/launch_sim.sh -RenderOffScreen` 可以不显示窗口。

### 2. 使用 PX4-SITL（可选）

启动顺序很重要，先 PX4，再 UE：

```bash
# 终端 1：在你的 PX4-Autopilot 目录里启动，它会停在等待模拟器连接
make px4_sitl_default none_iris

# 终端 2：用 PX4 的 settings 启动 UE
SETTINGS=$(realpath configs/airsim/settings_px4.json) ./scripts/launch_sim.sh

# 终端 3：等 PX4 终端出现 EKF 就绪后再运行脚本或测试
```
**注意**：PX4-SITL和实际部署的时候一样，会存在漂移的情况，需要一段时间收敛，因此，在仿真中，优先采用SimpleFlight，保证low-level的运动精度

### 3. 运行示例

```bash
python scripts/demo.py
```

`demo.py` 会起飞，用 `StraightForward` 策略前进 5 步，然后降落。输出保存在 `outputs/smoke/`：

```
outputs/smoke/
├── frames/0000.jpg ...    每一步决策时看到的图像
└── log.jsonl              每步一行：时间戳、推理耗时、指令、done、info
```

`frames/0007.jpg` 对应 `log.jsonl` 里 `"step": 7` 那一行，方便事后复盘模型为什么这么飞。

## 接入自己的 VLN 算法

继承 `BasePolicy`，实现 `act`：

```python
from sim.algo.base_policy import BasePolicy
from sim.sim_types import Observation, PolicyOutput, VelCmd

class MyPolicy(BasePolicy):
    def reset(self, instruction: str) -> None:
        super().reset(instruction)       # 记录指令
        self.history = []                # 清空历史，保证 episode 之间互不影响

    def act(self, obs: Observation) -> PolicyOutput:
        # obs.rgb: (H, W, 3) 的 RGB uint8 图像
        # 调用你的模型，得到动作后：
        cmd = VelCmd(vx=1.0, vy=0.0, vz=0.0, yaw_rate=0.0, duration_s=1.0)
        return PolicyOutput(cmd=cmd, done=False, info={"raw": "模型原始输出"})
```

`PolicyOutput` 的含义：

- `cmd`：要执行的速度指令；`None` 表示这一步原地悬停
- `done`：策略认为任务已完成（STOP）
- `info`：模型原始输出、推理细节等，只写进日志，不影响飞行

然后用 `run_episode(platform, MyPolicy(), "你的导航指令", "outputs/xxx", max_steps)` 运行。

换成别的仿真平台时，只需要继承 `BasePlatform` 并实现 `connect / get_observation / takeoff / hover / land / move_by_vel / stop`，算法和 runner 都不用改。

## 测试

`tests/flight_check.py` 是**联机飞行检查**，会真的起飞和移动，运行前必须先启动 UE 环境（使用 PX4 的 settings 时还需要先启动 PX4）。它检查：悬停是否稳定、前后左右移动的距离、转角、连续指令（走正方形）。详见 [`tests/README.md`](tests/README.md)。

```bash
python tests/flight_check.py FlightCheck.test_1_hover -v      # 只测悬停
python tests/flight_check.py -k turn -v                       # 按关键字筛选
python tests/flight_check.py -v                               # 不指定 = 全部运行
```

注意：不指定测试函数就会运行全部检查。每次运行都是"起飞 → 检查 → 自动降落"，飞机前后左右需要各留出至少 3 米的空地。

## 已知限制

- 速度指令是阻塞的，且 `duration_s` 目前要求不小于 1 秒。
- 每步之间的推理期间没有新指令，飞机会减速甚至悬停，所以是 stop-and-go 飞行，不是连续飞行；同一个模型在推理速度不同的机器上，轨迹会有差异。
- 速度接口无法精确控制位移，实际距离会因加减速和刹车距离有误差。
- 只支持机体系速度控制；`_move_by_vel_world` 和 `set_init_pos`（更换出生点）还没有实现。
- `Observation` 目前只有 RGB 图像和时间戳，没有深度和位姿。
- PX4-SITL 下的前进测试中，观察到前进约 3.4 m 时有约 0.4 m 的向右侧滑，航向基本不变，原因尚未确认。

