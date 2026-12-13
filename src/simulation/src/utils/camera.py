import numpy as np

from simulation import config as c


def camera_color_profile(image: np.ndarray) -> np.ndarray:
    """Return a 1-D red/green profile across the camera's horizontal view.

    For a full image, each output value represents one screen column and shows
    the balance of detected green versus red pixels in the lower half: positive
    means more green, negative means more red, and zero means neither or balanced.
    For a 1-D view shaped (3, width), each value classifies that position:
    +1 means green, -1 means red, and 0 means neither.
    """
    if c.camera_vertical_resolution > 1:
        # Use the lower half of the full frame for the column profile.
        roi = image[image.shape[0] // 2 :, :, :]
        red_channel = roi[:, :, 0].astype(np.int16)
        green_channel = roi[:, :, 1].astype(np.int16)
        blue_channel = roi[:, :, 2].astype(np.int16)

        red = (
            (red_channel > 40)
            & (red_channel > green_channel * 1.1)
            & (red_channel > blue_channel * 1.1)
        )
        green = (
            (green_channel > 40)
            & (green_channel > red_channel * 1.1)
            & (green_channel > blue_channel * 1.1)
        )

        signed = green.astype(np.float32) - red.astype(np.float32)
        colored_count = (red | green).sum(axis=0)
        return signed.sum(axis=0) / np.maximum(colored_count, 1)

    else : 
       # The 1-D camera view has one row per color channel and one column per position.
       image = np.asarray(image, dtype=np.int16).reshape(
           3,
           c.camera_horizontal_resolution,
       )
       red_channel = image[0, :]
       green_channel = image[1, :]
       blue_channel = image[2, :]

       red = (
           (red_channel > 40)
           & (red_channel > green_channel * 1.1)
           & (red_channel > blue_channel * 1.1)
       )
       green = (
           (green_channel > 40)
           & (green_channel > red_channel * 1.1)
           & (green_channel > blue_channel * 1.1)
       )
       # red and green are masks of their respective channels. They are boolean arrays with 1 if a channel intensity meets the 3 conditions all together
       # then we return the difference in the score so that for example when green predominates, red is 0, green is 1 so green - red gives +1 which means each greener pixel is +1, each redder pixel is -1

       # There is one RGB sample per position, so each score is -1, 0, or +1.
       return green.astype(np.float32) - red.astype(np.float32)


# ---------------------------------------------------------------------------
# Webots image <-> observation conversion.

# Layout contract for the "Cam" observation:
#   * 2D camera (camera_vertical_resolution > 1, no Lidar):
#       RGB image of shape (H, W, 3), flattened row-major -> length H*W*3.
#       Rebuild with cam.reshape(H, W, 3)  (numpy)
#       or cam.reshape(B, H, W, 3).permute(0, 3, 1, 2)  (torch, -> B,3,H,W).
#   * 1D camera (camera_vertical_resolution == 1, with Lidar):
#       one value per column: +1 green, -1 red, 0 anything else.
# ---------------------------------------------------------------------------


def webots_image_to_rgb(raw: bytes, height: int, width: int) -> np.ndarray:
    """Convert Camera.getImage() bytes (BGRA, row-major) to an (H, W, 3) RGB array."""
    bgra = np.frombuffer(raw, dtype=np.uint8).reshape(height, width, 4)
    return bgra[:, :, 2::-1]  # BGR(A) -> RGB, drops alpha


def camera_obs_from_rgb(rgb: np.ndarray) -> np.ndarray:
    """Build the flat float32 "Cam" observation from an (H, W, 3) RGB image."""
    if c.camera_vertical_resolution > 1:
        return rgb.astype(np.float32).reshape(-1)
    # 1D camera: classify the single row, shape (3, W) as camera_color_profile expects.
    return camera_color_profile(rgb[0].T)


def camera_obs_to_image(cam: np.ndarray) -> np.ndarray:
    """Inverse of camera_obs_from_rgb for the 2D camera: flat obs -> (H, W, 3)."""
    return np.asarray(cam).reshape(
        c.camera_vertical_resolution, c.camera_horizontal_resolution, 3
    )
