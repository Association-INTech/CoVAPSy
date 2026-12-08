import os
import shutil
import sys
from logging import DEBUG
from pathlib import Path
from simulation import config as c

from simulation import VehicleEnv

#os.environ["__NV_PRIME_RENDER_OFFLOAD"] = "1"
#os.environ["__GLX_VENDOR_LIBRARY_NAME"] = "nvidia"

if __name__ == "__main__":
    print("[1/4] Importing PyTorch, Stable-Baselines3 & PitWall...", flush=True)
    from stable_baselines3 import PPO, SAC
    from stable_baselines3.common.vec_env import SubprocVecEnv
    from simulation import config as c
    from utils import onnx_utils

    PITWALL_DIR = Path(__file__).resolve().parents[3] / "PitWall"
    sys.path.insert(0, str(PITWALL_DIR))
    from sb3_callback import TelemetryCallback

    shutil.rmtree(c.FIFO_DIR, ignore_errors=True)
    os.makedirs(c.FIFO_DIR, exist_ok=True)

    algo = "SAC" if c.continuous_actions else "PPO"
    model_name = f"{algo}_{c.ExtractorClass.__name__}"
    model_name += f"context_{c.context_size}"

    telemetry_cb = TelemetryCallback(
        run_name=f"{algo}_{c.MODEL_ARCH}_ctx{c.context_size}",
        # default only: each episode carries its own map and count in `info` (see VehicleEnv)
        n_checkpoints=c.N_CHECKPOINTS_PER_MAP[c.map_index(0)],
        log_dir=str(PITWALL_DIR / "logs"),
        meta={
            "map": f"piste{c.map_index(0)}",
            "lidar_res": c.lidar_horizontal_resolution,
            "n_sims": c.n_simulations,
        },
    )

    print("[2/4] Launching Webots (--no-rendering) & waiting for pipes...", flush=True)
    envs = SubprocVecEnv(
        [
            lambda sr=simulation_rank, vr=vehicle_rank: VehicleEnv(sr, vr)
            for vehicle_rank in range(c.n_vehicles)
            for simulation_rank in range(c.n_simulations)
        ]
    )

    print("[3/4] Initializing PPO model...", flush=True)
    save_path = c.save_dir / "checkpoints" / model_name
    save_path.mkdir(parents=True, exist_ok=True)

    valid_files = [x for x in save_path.iterdir() if x.name.rstrip(".zip").isnumeric()]

    if valid_files:
        model_path = max(valid_files, key=lambda x: int(x.name.rstrip(".zip")))
        print(f"Loading model {model_path.name}", flush=True)
        if c.continuous_actions:
            model = SAC.load(model_path, env=envs, **c.sac_args)
        else:
            model = PPO.load(model_path, envs, **c.ppo_args, policy_kwargs=c.policy_kwargs)
        i = int(model_path.name.rstrip(".zip")) + 1
        print(f"Model found, loading {model_path}", flush=True)
    else:
        if c.continuous_actions:
            model = SAC("MultiInputPolicy", envs, **c.sac_args, policy_kwargs=c.policy_kwargs)
        else:
            model = PPO("MultiInputPolicy", envs, **c.ppo_args, policy_kwargs=c.policy_kwargs)
        i = 0
        print("Model not found, creating a new one", flush=True)

    print("model hyper parameters:")
    print(f"{model.learning_rate=}")
    print(f"{model.gamma=}")
    print(f"{model.verbose=}")
    if c.continuous_actions:
        print(f"{model.buffer_size=}")
        print(f"{model.train_freq=}")
        print(f"{model.gradient_steps=}")
    else:
        print(f"{model.n_steps=}")
        print(f"{model.n_epochs=}")
    print(f"{model.batch_size=}")
    print(f"{model.device=}", flush=True)

    while True:
        print(f"[4/4] Iteration {i}: exporting ONNX & starting PPO learn()...", flush=True)
        # onnx_utils.export_onnx(
        #     model,
        #     str(c.save_dir / f"model_{c.ExtractorClass.__name__}.onnx"),
        # )
        # onnx_utils.test_onnx(model)

        if c.LOG_LEVEL <= DEBUG:
            from utils import PlotModelIO

            model.learn(
                total_timesteps=c.total_timesteps,
                progress_bar=False,
                callback=[PlotModelIO(), telemetry_cb],
            )
        else:
            model.learn(
                total_timesteps=c.total_timesteps,
                progress_bar=True,
                callback=telemetry_cb,
            )

        print("iteration over", flush=True)
        model.save(save_path / str(i))
        i += 1
