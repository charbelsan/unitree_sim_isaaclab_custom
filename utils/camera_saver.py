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
        self.save_dir = Path(save_dir)
        self.save_dir.mkdir(exist_ok=True)
        self.latest_frame_path = self.save_dir / "g1_camera_latest.png"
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

            # Save to file
            cv2.imwrite(str(self.latest_frame_path), image_bgr)

            # Also save with timestamp for before/after comparison
            timestamp_path = self.save_dir / f"g1_camera_{camera_name}_{int(time.time()*1000)}.png"
            cv2.imwrite(str(timestamp_path), image_bgr)

            return True
        except Exception as e:
            print(f"[CameraSaver] Error saving frame: {e}")
            return False

    def get_latest_frame_path(self) -> str:
        """Get path to latest saved frame"""
        return str(self.latest_frame_path)
