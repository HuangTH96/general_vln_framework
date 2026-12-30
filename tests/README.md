# 平台测试

[AirSim 仿真检查](#airsim-仿真检查) · [Tello 真机检查](#tello-真机检查)

## AirSim 仿真检查

在`vln-dev` 根目录运行以下测试：
```bash
python tests/flight_check.py FlightCheck.test_1_hover -v          # 只测悬停
python tests/flight_check.py FlightCheck.test_2_forward -v        # 只测前进
python tests/flight_check.py FlightCheck.test_2_forward FlightCheck.test_4_left -v   # 指定多个
python tests/flight_check.py -k turn -v                           # 按名字关键字筛选（这里会选中左转和右转）
python tests/flight_check.py -v                                   # 不指定就是全部运行
```

## Tello 真机检查

从项目根目录运行 [`tello_flight_check.py`](tello_flight_check.py)。窗口模式需要 Python Tk 和图形桌面（WSL 可用 WSLg）。

### 1. 离线检查

以下命令不连接飞机。键盘自测窗口标有 **OFFLINE TEST**。聚焦窗口后按住 W 查看高亮，松开后高亮应消失。按 X 或 Esc 退出。

```bash
python tests/tello_flight_check.py --help
python tests/tello_flight_check.py --keyboard-test
```

### 2. 地面检查（不起飞）

在项目根目录运行 `python -m pip install -e . numpy djitellopy==2.5.0` 安装实机测试依赖。连接 Tello Wi-Fi 后，运行以下命令检查电量、状态更新及图传。

```bash
python tests/tello_flight_check.py
```

### 3. 实飞检查

**以下两种模式都会真实起飞。** 地面检查通过后，确认场地开阔、人员远离飞机，再在前台终端选择一种模式运行。

- `python tests/tello_flight_check.py --takeoff` 需要输入 `TAKEOFF hover` 确认，起飞后悬停 5 秒再降落。
- `python tests/tello_flight_check.py --takeoff --interactive` 会打开 **LIVE FLIGHT** 窗口。窗口可能自动获得焦点，地面检查通过后倒计时 3 秒自动起飞，无需输入确认。等到 **Ready** 后再操作。

| 按键 | 动作 |
|---|---|
| W/S、A/D、R/F、Q/E | 按住前后、左右、升降或转向，松开归零 |
| 空格 | 中断动作并悬停。失焦后回到窗口，松开方向键并按空格恢复 |
| P | 测试正方形航线 |
| K | 重新开始空闲保活观察 |
| T | 开始 8 秒空闲超时测试，随后降落 |
| X、Esc 或关闭窗口 | 请求降落并退出 |

窗口连续 0.6 秒未刷新会中断运动。保持焦点且在 2 秒内恢复刷新时自动解锁，旧动作不会自动继续。连续 2 秒未刷新会请求降落。遥测异常、低电量和 60 秒空闲保护独立生效。

每次连接测试在 `outputs/tello_checks/` 下按时间和模式保存 `report.json`、`events.jsonl` 和 `telemetry.csv`。报告中的 `rc_checks` 记录本地发包检查，`steps` 中的 `response` 记录遥测响应。两者均不能证明实际位移。降落后请现场确认飞机已落地并停桨。
