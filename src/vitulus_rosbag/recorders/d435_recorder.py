"""
D435Recorder — recorder for Intel RealSense D435 RGB-D camera.

Topics recorded:
  /d435/color/image_raw
  /d435/aligned_depth_to_color/image_raw
  /d435/color/camera_info

All behaviour is inherited from BagRecorder.  This subclass exists so that
future D435-specific overrides (e.g. custom pre-processing, additional metadata
topics) have a clean home.
"""

from vitulus_rosbag.recorder_base import BagRecorder


class D435Recorder(BagRecorder):
    """Rosbag recorder for the D435 RGB-D camera stream."""
    # No customisation required yet — BagRecorder driven entirely by YAML config.
    pass
