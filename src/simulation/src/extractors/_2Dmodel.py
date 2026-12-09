import torch
import torch.nn as nn
from gymnasium import spaces
from stable_baselines3.common.torch_layers import BaseFeaturesExtractor

class CameraOnlyExtractor(BaseFeaturesExtractor):
    # Read by config.py on the class itself (before any instance exists) to
    # build the environment's observation space, same as in the template.
    lidar_horizontal_resolution = 0
    camera_horizontal_resolution = 200
    camera_vertical_resolution = 100
    n_sensors = 1
    context_size = 1

    features_dim_out = 64

    active_obs = [
        "Collision", 
        "Cam"
    ]

    def __init__(
        self,
        space: spaces.Dict,
        device: str = "cpu",
    ):
        assert "Lidar" not in space.spaces and "Cam" in space.spaces
        if (
            "Lidar" in space.spaces
            and "Cam" in space.spaces
            and self.camera_horizontal_resolution != 0
            and getattr(self, "camera_vertical_resolution", 1) == 1
            and self.lidar_horizontal_resolution != self.camera_horizontal_resolution
        ):
            raise NotImplementedError(
                "Unhomogenous lidar and camera shape is only supported if camera_horizontal_resolution == 0"
            )
        in_channels = 3
        # each color has a resolution of cam_hor * cam_ver
        # the input is of shape (B, 3, H, W)
        cnn = nn.Sequential(
            nn.Conv2d(in_channels, 16, kernel_size=5, stride=2, padding=2, device=device),
            nn.ReLU(),
            nn.MaxPool2d(kernel_size=2),
            nn.Conv2d(16, 32, kernel_size=3, stride=2, padding=1, device=device),
            nn.ReLU(),
            nn.Conv2d(32, 64, kernel_size=3, stride=2, padding=1, device=device),
            nn.ReLU(),
            nn.AdaptiveAvgPool2d((1, 1)),
            nn.Flatten(),
            nn.Linear(64, self.features_dim_out, device=device),
            nn.ReLU(),
        )

        super().__init__(space, self.features_dim_out)
        self.cnn = cnn

    def forward(self, observations: dict[str, torch.Tensor]) -> torch.Tensor:
        cam = observations["Cam"][:, -1, :]  # latest frame: [B, W * H * 3] from Webots getImageArray() [W][H][3]
        x = (
            cam.reshape(-1, self.camera_horizontal_resolution, self.camera_vertical_resolution, 3)
            .permute(0, 3, 2, 1)
            / 255.0
        )  # (B, W, H, 3) -> (B, 3, H, W)
        return self.cnn(x)