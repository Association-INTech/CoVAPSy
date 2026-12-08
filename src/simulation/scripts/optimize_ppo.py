import os
from typing import Any
import time

import gymnasium
import optuna
import torch
import numpy as np

from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import EvalCallback
from stable_baselines3.common.vec_env import SubprocVecEnv
from stable_baselines3.common.callbacks import BaseCallback

from simulation import VehicleEnv
from simulation import config as c

"""
PPO hyperparameter search with Optuna.

- Runs N_TRIALS trials, each training PPO with hyperparameters picked by Optuna
  (n_steps, batch_size, n_epochs, learning_rate, gamma, ent_coef, clip_range).
- Lauches 2* c.n_simulations webot simulations , half for training and the other half for evaluation, each with c.n_vehicles vehicles.
- Every trial trains for the same 30 min (not the same number of timesteps),
  so faster configs get more updates and the search accounts for training time.
- The model is evaluated every 5 min of training (eval time not counted);
  score = mean reward of the last 3 evaluations.
- First 20% of trials are random, then TPE focuses on what worked. Trials below
  the median are stopped early, but never before 15 min.
- Results are saved in ppo_hyperparameter_optimization.db: rerun to resume,
  Ctrl+C to stop and print the best trial.

Run (from src/simulation/scripts):
    uv run <this_file>.py
Watch results (then open http://127.0.0.1:8080):
    uv run optuna-dashboard sqlite:///Relative/path/to/ppo_{c.ExtractorClass.__name__}_optimization.db
"""

os.environ["__GLX_VENDOR_LIBRARY_NAME"] = "nvidia"
os.environ["__NV_PRIME_RENDER_OFFLOAD"] = "1"

MAX_STEPS = 2000  # maximum number of steps per episode
N_TRIALS = 20
TPE_STARTUP_TRIALS = N_TRIALS // 5  # first 20% of trials are random, then TPE
N_TRAIN_ENVS = c.n_vehicles * c.n_simulations
TOTAL_TRAINING_TIME = 20  #Training time per trial in minute


def sample_ppo_params(trial: optuna.Trial) -> dict[str, Any]:
    """Sampler for PPO hyperparameters."""
    # Refine the search around the best result from the first short run.
    n_steps_pow = trial.suggest_int("n_steps_pow", 4, 10)
    gamma = gamma = 1 - trial.suggest_float("one_minus_gamma", 1e-3, 8e-3, log=True)
    learning_rate = trial.suggest_float("learning_rate", 5e-5, 2.5e-4, log=True)
    ent_coef = trial.suggest_float("ent_coef", 1e-6, 5e-4, log=True)
    n_epochs = trial.suggest_int("n_epochs", 2, 4)
    batch_size_pow = trial.suggest_int("batch_size_pow", 5, 7)
    clip_range = trial.suggest_float("clip_range", 0.12, 0.2)

    batch_size = 2**min(batch_size_pow,n_steps_pow)
    n_steps = 2**n_steps_pow

    # Display true values
    trial.set_user_attr("n_steps", n_steps)

    return {
        "n_steps": n_steps,
        "gamma": gamma,
        "learning_rate": learning_rate,
        "ent_coef": ent_coef,
        "n_epochs": n_epochs,
        "batch_size": batch_size,
        "clip_range": clip_range,
    }


class TrialEvalCallback(EvalCallback):
    # Evaluates every report_every_s seconds of TRAINING time, reports to Optuna,
    # and stops once budget_s seconds of training time have passed (eval time excluded).

    def __init__(
            self, 
            eval_env, 
            trial, 
            budget_s=1800, 
            report_every_s=300,
            n_eval_episodes=5, 
            deterministic=True, 
            verbose=0
        ):
        # eval_freq=1: the parent evaluates every time it is called; we decide when below
        super().__init__(eval_env=eval_env, n_eval_episodes=n_eval_episodes, eval_freq=1,
                         deterministic=deterministic, verbose=verbose)
        self.trial = trial
        self.budget_s = budget_s
        self.report_every_s = report_every_s
        self.is_pruned = False
        self.recent_rewards = []  # new list per trial

    def _on_training_start(self):
        super()._on_training_start()
        self.train_time = 0.0
        self.last_tick = time.monotonic()
        self.next_eval = self.report_every_s

    def _on_step(self) -> bool:
        now = time.monotonic()
        self.train_time += now - self.last_tick
        self.last_tick = now

        if self.train_time >= self.next_eval:
            self.next_eval += self.report_every_s
            continue_training = super()._on_step()   # runs the evaluation
            self.last_tick = time.monotonic()        # don't count eval time against the budget
            self.recent_rewards.append(float(self.last_mean_reward))
            # eval n happens at n * report_every_s of training time, so this step is a time axis
            self.trial.report(self.last_mean_reward, step=len(self.recent_rewards))
            if self.trial.should_prune():
                self.is_pruned = True
                return False
            if not continue_training:
                return False

        return self.train_time < self.budget_s   # False stops model.learn()


def optimize_ppo(trial: optuna.Trial) -> float:
    """Optuna objective function for PPO hyperparameter optimization."""
    vec_envs = None
    eval_envs = None

    try:
        # Sample PPO parameters
        ppo_params = sample_ppo_params(trial)

        kwargs = c.ppo_args.copy()
        kwargs.update(ppo_params)

        # Create training environments
        vec_envs = SubprocVecEnv(
            [
                lambda sr=simulation_rank, vr=vehicle_rank, ms=MAX_STEPS: VehicleEnv(sr, vr, ms)
                for vehicle_rank in range(c.n_vehicles)
                for simulation_rank in range(c.n_simulations)
            ]
        )

        # Create the model
        model = PPO("MlpPolicy", vec_envs, **kwargs, policy_kwargs=c.policy_kwargs)

        # Create the evaluation environment
        eval_envs = SubprocVecEnv(
            [
                lambda sr=simulation_rank, vr=vehicle_rank, ms=MAX_STEPS: VehicleEnv(sr, vr, ms)
                for vehicle_rank in range(c.n_vehicles)
                for simulation_rank in range(c.n_simulations, 2 * c.n_simulations)
            ]
        )

        eval_callback = TrialEvalCallback(
            eval_env=eval_envs,
            trial=trial,
            budget_s=TOTAL_TRAINING_TIME * 60,  # total training time per trial in seconds
            report_every_s=TOTAL_TRAINING_TIME * 60 // 7,   # 7 evals per trial
            n_eval_episodes=N_TRAIN_ENVS,
            deterministic=True,
        )

        model.learn(
            total_timesteps=10**12,   # Big number so the callback decides when to stop
            callback=eval_callback,
            progress_bar=False,       # a progress bar out of 10**12 is meaningless
        )

        if eval_callback.is_pruned:
            raise optuna.exceptions.TrialPruned()

        if len(eval_callback.recent_rewards) < 3:
            raise optuna.exceptions.TrialPruned()

        return float(np.mean(eval_callback.recent_rewards[-3:]))

    finally:
        try:
            if eval_envs is not None:
                eval_envs.close()
        finally:
            if vec_envs is not None:
                vec_envs.close()


if __name__ == "__main__":

    if not os.path.exists("/tmp/autotech/"):
        os.mkdir("/tmp/autotech/")

    os.system('if [ -n "$(ls /tmp/autotech)" ]; then rm /tmp/autotech/*; fi')

    torch.set_num_threads(1)  # Avoid multithreading issues with PyTorch

    sampler = optuna.samplers.TPESampler(
        n_startup_trials=TPE_STARTUP_TRIALS, multivariate=True
    )
    pruner = optuna.pruners.MedianPruner(
        n_startup_trials=TPE_STARTUP_TRIALS,
        n_warmup_steps=3,
        interval_steps=1,
    )

    study = optuna.create_study(
        study_name = f"ppo_{c.ExtractorClass.__name__}_optimization",
        storage = f"sqlite:///ppo_{c.ExtractorClass.__name__}_optimization.db",
        load_if_exists= True,
        direction="maximize",
        sampler=sampler,
        pruner=pruner,
    )

    try:
        study.optimize(optimize_ppo, n_trials=N_TRIALS)
    except KeyboardInterrupt:
        print("Optimization interrupted by user.")

    print(f"Number of finished trials: {len(study.trials)}")

    print("Best trial:")
    trial = study.best_trial

    print("  Value: ", trial.value)

    print("  Params: ")
    for key, value in trial.params.items():
        print(f"    {key}: {value}")

    print("  User attrs:")
    for key, value in trial.user_attrs.items():
        print(f"    {key}: {value}")