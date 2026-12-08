"""Pixel layout of the "Cam" observation, from Webots bytes to the extractor input."""

import gymnasium as gym
import numpy as np
import torch

RED, GREEN, BLUE, BLACK = (200, 10, 10), (10, 200, 10), (10, 10, 200), (0, 0, 0)


def bgra_bytes(rgb_image: np.ndarray) -> bytes:
    """Encode an (H, W, 3) RGB image the way Camera.getImage() returns it (BGRA)."""
    h, w, _ = rgb_image.shape
    bgra = np.zeros((h, w, 4), dtype=np.uint8)
    bgra[:, :, :3] = rgb_image[:, :, ::-1]
    bgra[:, :, 3] = 255
    return bgra.tobytes()


def test_1d_color_code(config_for):
    from utils.camera import camera_obs_from_rgb, webots_image_to_rgb

    c = config_for("resmemo")
    W = c.camera_horizontal_resolution
    img = np.zeros((1, W, 3), dtype=np.uint8)
    q = W // 4
    img[0, :q] = RED
    img[0, q : 2 * q] = GREEN
    img[0, 2 * q : 3 * q] = BLUE
    img[0, 3 * q :] = BLACK

    obs = camera_obs_from_rgb(webots_image_to_rgb(bgra_bytes(img), 1, W))

    assert obs.shape == (c.OBS_SPECS["Cam"],)
    assert np.all(obs[:q] == -1)
    assert np.all(obs[q : 2 * q] == 1)
    assert np.all(obs[2 * q :] == 0)  # blue and black are "not a marker"


def test_2d_layout_reaches_extractor_unchanged(config_for):
    from utils.camera import camera_obs_from_rgb, camera_obs_to_image, webots_image_to_rgb

    c = config_for("cameo")
    H, W = c.camera_vertical_resolution, c.camera_horizontal_resolution
    rng = np.random.default_rng(0)
    img = rng.integers(0, 256, size=(H, W, 3), dtype=np.uint8)

    obs = camera_obs_from_rgb(webots_image_to_rgb(bgra_bytes(img), H, W))
    assert obs.shape == (c.OBS_SPECS["Cam"],)
    np.testing.assert_array_equal(camera_obs_to_image(obs), img)

    # Same reshape as CameraOnlyExtractor.forward
    extractor_cls = c.ExtractorClass
    cam = torch.from_numpy(obs)[None]
    x = cam.reshape(-1, extractor_cls.camera_vertical_resolution, extractor_cls.camera_horizontal_resolution, 3)
    x = x.permute(0, 3, 1, 2)  # (B, 3, H, W)
    np.testing.assert_array_equal(x[0].numpy(), img.transpose(2, 0, 1).astype(np.float32))


def test_2d_extractor_sees_left_right(config_for):
    """A marker on the left half must not end up on the right half inside the CNN input."""
    c = config_for("cameo")
    H, W = c.camera_vertical_resolution, c.camera_horizontal_resolution
    img = np.zeros((H, W, 3), dtype=np.float32)
    img[:, : W // 2] = RED
    cam = torch.from_numpy(img.reshape(1, 1, -1))

    captured = {}
    space = gym.spaces.Dict({
        k: gym.spaces.Box(-255, 255, (c.context_size, c.OBS_SPECS[k]), np.float32) for k in c.active_obs
    })
    extractor = c.ExtractorClass(space)

    def grab_input(module, inp, out):
        captured["x"] = inp[0]  # returning None keeps the layer output unchanged

    extractor.cnn[0].register_forward_hook(grab_input)
    obs = {k: torch.zeros(1, c.context_size, c.OBS_SPECS[k]) for k in c.active_obs}
    obs["Cam"] = cam
    with torch.no_grad():
        extractor(obs)

    x = captured["x"][0]  # (3, H, W), scaled to [0, 1]
    assert x.shape == (3, H, W)
    assert torch.all(x[0, :, : W // 2] > 0.5) and torch.all(x[0, :, W // 2 :] == 0)
