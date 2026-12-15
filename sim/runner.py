import json, time
from pathlib import Path
from PIL import Image

def run_episode(platform, policy, instruction, out_dir, max_steps=50):
    out = Path(out_dir); (out / "frames").mkdir(parents=True, exist_ok=True)
    log = open(out / "log.jsonl", "w", encoding="utf-8")

    policy.reset(instruction)
    status = "max_steps"
    try:
        platform.takeoff()
        for step in range(max_steps):
            obs = platform.get_observation()
            Image.fromarray(obs.rgb).save(out / "frames" / f"{step:04d}.jpg")

            t0 = time.time()
            res = policy.act(obs)
            infer_s = time.time() - t0

            log.write(json.dumps({
                "step": step, "t": obs.timestamp, "infer_s": infer_s,
                "cmd": res.cmd.__dict__ if res.cmd else None,
                "done": res.done, "info": res.info,
            }, ensure_ascii=False, default=str) + "\n")
            log.flush()

            if res.done:
                status = "policy_done"
                break
            if res.cmd is None:
                platform.hover()
            else:
                platform.move_by_vel(res.cmd)
    except KeyboardInterrupt:
        status = "interrupted"
    except Exception as e:
        status = f"error: {e}"
        raise
    finally:
        log.close()
        platform.stop()   # 内部已做 hover + land + disarm
    return status