"""
Simple camera frame saver for visual verification
Saves latest camera frame to /tmp for MCP access
"""
import os
import cv2
import time
import numpy as np
from pathlib import Path

class CameraSaver:
    """Saves camera frames to file for external access"""

    def __init__(self, save_dir="/tmp"):
        # Allow multiple sims to run concurrently without fighting over `/tmp/g1_*_latest.*`.
        # This is also useful for debugging/validation runs (e.g., SAGE-3D GPU checks).
        save_dir = os.environ.get("G1_CAMERA_SAVE_DIR", save_dir)
        self.save_dir = Path(save_dir)
        self.save_dir.mkdir(exist_ok=True)
        self.latest_frame_path = self.save_dir / "g1_camera_latest.png"
        self.latest_depth_path = self.save_dir / "g1_depth_latest.npy"
        self.latest_depth_vis_path = self.save_dir / "g1_depth_vis_latest.png"
        print(f"[CameraSaver] Initialized, will save to {self.latest_frame_path}")

    def save_frame(self, image: np.ndarray, camera_name: str = "front_camera"):
        """Save a camera frame to file

        Args:
            image: RGB image as numpy array (H, W, 3)
            camera_name: Name of the camera
        """
        try:
            # Convert RGB to BGR for OpenCV
            if image.ndim == 3 and image.shape[2] == 3:
                image_bgr = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            else:
                image_bgr = image

            # Save to file atomically (avoid readers seeing partial writes).
            # OpenCV determines codec from the final extension, so keep the tmp extension as .png.
            tmp_latest = self.latest_frame_path.with_name(self.latest_frame_path.stem + ".tmp" + self.latest_frame_path.suffix)
            cv2.imwrite(str(tmp_latest), image_bgr)
            os.replace(str(tmp_latest), str(self.latest_frame_path))

            # Also save with timestamp for before/after comparison
            timestamp_path = self.save_dir / f"g1_camera_{camera_name}_{int(time.time()*1000)}.png"
            cv2.imwrite(str(timestamp_path), image_bgr)

            return True
        except Exception as e:
            print(f"[CameraSaver] Error saving frame: {e}")
            return False

    def save_depth(self, depth_m: np.ndarray, camera_name: str = "front_camera"):
        """Save a depth frame (meters) to /tmp for MCP access.

        Args:
            depth_m: Depth image in meters (H, W) float32/float64.
            camera_name: Name of the camera (used for timestamped file name).
        """
        try:
            d = np.asarray(depth_m)
            if d.ndim == 3 and d.shape[-1] == 1:
                d = d[..., 0]
            if d.ndim != 2:
                return False
            d = d.astype(np.float32, copy=False)

            # Save raw depth for downstream consumers, atomically.
            tmp_latest = self.latest_depth_path.with_suffix(self.latest_depth_path.suffix + ".tmp")
            with open(tmp_latest, "wb") as f:
                np.save(f, d)
            os.replace(str(tmp_latest), str(self.latest_depth_path))

            # Save a quick visualization (near=bright).
            d_vis = np.nan_to_num(d, nan=0.0, posinf=0.0, neginf=0.0)
            # Clip to 10m for visualization
            d_vis = np.clip(d_vis, 0.0, 10.0)
            img = (255.0 * (1.0 - (d_vis / 10.0))).astype(np.uint8)
            img_bgr = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
            tmp_vis = self.latest_depth_vis_path.with_name(self.latest_depth_vis_path.stem + ".tmp" + self.latest_depth_vis_path.suffix)
            cv2.imwrite(str(tmp_vis), img_bgr)
            os.replace(str(tmp_vis), str(self.latest_depth_vis_path))

            # Timestamped artifacts for debugging
            ts = int(time.time() * 1000)
            np.save(str(self.save_dir / f"g1_depth_{camera_name}_{ts}.npy"), d)
            cv2.imwrite(str(self.save_dir / f"g1_depth_vis_{camera_name}_{ts}.png"), img_bgr)
            return True
        except Exception as e:
            print(f"[CameraSaver] Error saving depth: {e}")
            return False

    def get_latest_frame_path(self) -> str:
        """Get path to latest saved frame"""
        return str(self.latest_frame_path)
