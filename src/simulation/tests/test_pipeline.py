"""Config -> extractor -> ONNX export -> onnxruntime, for each architecture.

Catches the class of bugs where an architecture crashes before Webots even
starts (missing class attributes, wrong observation keys, broken export).
"""

import gymnasium as gym
import numpy as np
import onnxruntime as ort
import pytest
import torch
from conftest import SUPPORTED_ARCHS, UNSUPPORTED_ARCHS

ALL_ARCHS = SUPPORTED_ARCHS + [
    pytest.param(a, marks=pytest.mark.xfail(reason="extractor not ported to the dict-obs contract"))
    for a in UNSUPPORTED_ARCHS
]


class DummyEnv(gym.Env):
    """Same spaces as VehicleEnv, without the FIFOs and Webots."""

    def __init__(self, c):
        self.observation_space = gym.spaces.Dict({
            k: gym.spaces.Box(-255.0, 255.0, shape=(c.context_size, c.OBS_SPECS[k]), dtype=np.float32)
            for k in c.active_obs
        })
        if c.continuous_actions:
            self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(2,), dtype=np.float32)
        else:
            self.action_space = gym.spaces.MultiDiscrete([c.n_actions_steering, c.n_actions_speed])

    def reset(self, *, seed=None, options=None):
        return self.observation_space.sample(), {}

    def step(self, action):
        return self.observation_space.sample(), 0.0, False, False, {}


def random_obs(c, batch: int) -> dict[str, np.ndarray]:
    rng = np.random.default_rng(0)
    return {
        k: rng.uniform(0, 10, size=(batch, c.context_size, c.OBS_SPECS[k])).astype(np.float32)
        for k in c.active_obs
    }


@pytest.mark.parametrize("arch", ALL_ARCHS)
def test_config_loads(config_for, arch):
    c = config_for(arch)
    assert c.MODEL_ARCH == arch
    assert c.context_size >= 1
    assert set(c.active_obs) <= set(c.OBS_SPECS)
    assert c.obs_size == sum(c.OBS_SPECS[k] for k in c.active_obs)


@pytest.mark.parametrize("arch", SUPPORTED_ARCHS)
def test_supervisor_gets_collision(config_for, arch):
    # controller_world_supervisor.step() does c.active_obs.index("Collision")
    c = config_for(arch)
    assert "Collision" in c.active_obs
    assert c.OBS_SPECS["Collision"] == 1


@pytest.mark.parametrize("arch", SUPPORTED_ARCHS)
def test_extractor_forward(config_for, arch):
    c = config_for(arch)
    env = DummyEnv(c)
    extractor = c.ExtractorClass(env.observation_space)
    obs = {k: torch.from_numpy(v) for k, v in random_obs(c, 3).items()}
    with torch.no_grad():
        out = extractor(obs)
    assert out.shape == (3, extractor.features_dim)
    assert torch.isfinite(out).all()


@pytest.mark.parametrize("continuous", [False, True], ids=["PPO", "SAC"])
@pytest.mark.parametrize("arch", SUPPORTED_ARCHS)
def test_onnx_export_matches_torch(config_for, arch, continuous, tmp_path, monkeypatch):
    from stable_baselines3 import PPO, SAC

    from utils import onnx_utils

    c = config_for(arch)
    monkeypatch.setattr(c, "continuous_actions", continuous)
    env = DummyEnv(c)
    if continuous:
        model = SAC("MultiInputPolicy", env, policy_kwargs=c.policy_kwargs, buffer_size=10, device="cpu")
    else:
        model = PPO("MultiInputPolicy", env, policy_kwargs=c.policy_kwargs, n_steps=8, batch_size=8, device="cpu")

    path = tmp_path / f"{arch}.onnx"
    onnx_utils.export_onnx(model, str(path))

    session = ort.InferenceSession(str(path))
    # ONNX drops inputs the graph never reads (e.g. Collision, only used by the supervisor)
    names = [i.name for i in session.get_inputs()]
    assert names == [k for k in c.active_obs if k in names]
    assert "Collision" not in names

    obs = random_obs(c, 4)
    y_onnx = onnx_utils.run_onnx_model(session, obs)
    torch_model = onnx_utils.get_torch_model(model).eval()
    with torch.no_grad():
        y_torch = torch_model(*(torch.from_numpy(obs[k]) for k in c.active_obs)).numpy()

    assert y_onnx.shape == y_torch.shape
    np.testing.assert_allclose(y_onnx, y_torch, atol=1e-4, rtol=1e-4)


def test_penalties_are_negative(config_for):
    # The supervisor adds these as-is: a positive value would reward crashing.
    c = config_for("cameo")
    assert c.collision_reward < 0
    assert c.opponent_bump_reward < 0
