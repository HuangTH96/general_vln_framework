import json, time
from pathlib import Path
from PIL import Image

from sim.platform.airsim_platform import AirSimPlatform
from sim.algo.straightforward.sf_observation import SFObservation
from sim.algo.straightforward.sf_action_adapter import SFAction, SFAdapter

def get_obs(platform:AirSimPlatform):
    return SFObservation(
        rgb = platform.get_rgb(),
        timestamp = time.time()
    ) 
def run_episode(
    platform: AirSimPlatform, 
    policy, 
    instruction, 
    out_dir, 
    max_steps=10
):
    """ 运行一个 episode：起飞 → 循环(观测 → 决策 → 执行) → 降落。

    工作原理（stop-and-go 模式，每一步严格串行）：
        1. platform.get_observation()   从仿真器取一帧图像
        2. policy.act(obs)              算法根据图像和指令输出动作
        3. platform.move_by_vel(cmd)    执行动作 cmd.duration_s 秒（阻塞）
        4. 回到第 1 步，直到策略输出 done 或达到 max_steps   

    输出目录结构：
        out_dir/frames/0000.jpg ...   每一步决策时看到的图像
        out_dir/log.jsonl             每步一行 JSON：指令、动作、推理耗时、模型附加信息

    返回值 status：
        "policy_done"  策略自己判断任务完成
        "max_steps"    到达步数上限仍未结束
        "interrupted"  用户按了 Ctrl+C
    """
    
    # 创建输出目录；parents=True 会连同上级目录一起创建，exist_ok=True 表示已存在也不报错
    out = Path(out_dir); 
    (out / "frames").mkdir(parents=True, exist_ok=True)

    # jsonl 格式：每步写一行 JSON，便于事后逐行读取和分析
    log = open(out / "log.jsonl", "w", encoding="utf-8")

    policy.reset(instruction)
    status = "max_steps"
    action_adapter = SFAdapter()
    action_adapter.reset()
    try:
        platform.takeoff()
        for step in range(max_steps):
            obs = get_obs(platform=platform)
            Image.fromarray(obs.rgb).save(out / "frames" / f"{step:04d}.jpg")

            t0 = time.time()
            res: SFAction = policy.act(obs)
            vel_cmd = action_adapter.to_vel_cmd(res)
            infer_s = time.time() - t0

            log.write(json.dumps({
                "step": step, "t": obs.timestamp, "infer_s": infer_s,
                "cmd": vel_cmd.__dict__ if vel_cmd else None,
                "done": res.done
            }, ensure_ascii=False, default=str) + "\n")
            log.flush()

            if res.done:
                status = "policy_done"
                print(f"执行完{max_steps}\n")
                break
            if res is None:
                platform.hover()
            else:
                platform.move_by_vel(vel_cmd)
    except KeyboardInterrupt:
        status = "interrupted"
    except Exception as e:
        status = f"error: {e}"
        raise
    finally:
        log.close()
        platform.stop()   # 内部已做 hover + land + disarm
    return status