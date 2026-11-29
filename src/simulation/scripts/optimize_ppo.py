# Standard library
import os
from typing import Any

# Third-party
import gymnasium
import optuna
import torch

from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import EvalCallback
from stable_baselines3.common.vec_env import SubprocVecEnv

# CoVAPSy
from simulation import VehicleEnv
from simulation import config as c

os.environ["__GLX_VENDOR_LIBRARY_NAME"] = "nvidia"
os.environ["__NV_PRIME_RENDER_OFFLOAD"] = "1"


def sample_ppo_params(trial: optuna.Trial) -> dict[str, Any]:
    """Sampler for PPO hyperparameters."""
    # From 2**5=32 to 2**12=4096
    n_steps_pow = trial.suggest_int("n_steps_pow", 5, 12)
    gamma = trial.suggest_float("gamma", 0.97, 0.9999)
    learning_rate = trial.suggest_float("learning_rate", 3e-5, 3e-3, log=True)
    ent_coef = trial.suggest_float("ent_coef", 0.000001, 0.2, log=True)
    n_epochs = trial.suggest_int("n_epochs", 3, 20)
    batch_size_pow = trial.suggest_int("batch_size_pow", 5, 10)
    clip_range = trial.suggest_float("clip_range", 0.1, 0.3)

    batch_size = 2**batch_size_pow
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
    """Callback used for evaluating and reporting a trial."""

    def __init__(
        self,
        eval_env: gymnasium.Env,
        trial: optuna.Trial,
        n_eval_episodes: int = 5,
        eval_freq: int = 10000,
        deterministic: bool = True,
        verbose: int = 0,
    ):
        super().__init__(
            eval_env=eval_env,
            n_eval_episodes=n_eval_episodes,
            eval_freq=eval_freq,
            deterministic=deterministic,
            verbose=verbose,
        )
        self.trial = trial
        self.eval_idx = 0
        self.is_pruned = False

    def _on_step(self) -> bool:
        if self.eval_freq > 0 and self.n_calls % self.eval_freq == 0:
            continue_training = super()._on_step()
            self.eval_idx += 1
            self.trial.report(self.last_mean_reward, self.eval_idx)

            # Prune trial if needed.
            if self.trial.should_prune():
                self.is_pruned = True
                return False

            return continue_training

        return True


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
                lambda sr=simulation_rank, vr=vehicle_rank: VehicleEnv(sr, vr)
                for vehicle_rank in range(c.n_vehicles)
                for simulation_rank in range(c.n_simulations)
            ]
        )

        # Create the model
        model = PPO("MlpPolicy", vec_envs, **kwargs, policy_kwargs=c.policy_kwargs)

        # Create the evaluation environment
        eval_envs = SubprocVecEnv(
            [
                lambda sr=simulation_rank, vr=vehicle_rank: VehicleEnv(sr, vr)
                for vehicle_rank in range(c.n_vehicles)
                for simulation_rank in range(c.n_simulations, 2 * c.n_simulations)
            ]
        )

        eval_callback = TrialEvalCallback(
            eval_env=eval_envs,
            trial=trial,
            n_eval_episodes=5,
            eval_freq=10000,
            deterministic=True,
            verbose=0,
        )

        model.learn(
            total_timesteps=c.total_timesteps,
            callback=eval_callback,
            progress_bar=True,
        )

        if eval_callback.is_pruned:
            raise optuna.exceptions.TrialPruned()

        return eval_callback.last_mean_reward

    finally:
        os.system('if [ -n "$(ls /tmp/autotech)" ]; then rm /tmp/autotech/*; fi')
        os.system('pkill -9 webots')


if __name__ == "__main__":

    if not os.path.exists("/tmp/autotech/"):
        os.mkdir("/tmp/autotech/")

    os.system('if [ -n "$(ls /tmp/autotech)" ]; then rm /tmp/autotech/*; fi')

    torch.set_num_threads(1)  # Avoid multithreading issues with PyTorch

    sampler = optuna.samplers.TPESampler(n_startup_trials=10, multivariate=True)
    pruner = optuna.pruners.MedianPruner(
        n_startup_trials=5,
        n_warmup_steps=5,
        interval_steps=1,
    )

    study = optuna.create_study(
        study_name="ppo_hyperparameter_optimization",
        direction="maximize",
        sampler=sampler,
        pruner=pruner,
    )

    try:
        study.optimize(optimize_ppo, n_trials=50, timeout=36000)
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