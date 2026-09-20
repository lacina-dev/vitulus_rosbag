#!/usr/bin/env python3
"""
vitulus_rosbag_node — ROS node that loads recorder definitions from a YAML
config file and keeps them running until shutdown.

Usage
-----
  rosrun vitulus_rosbag vitulus_rosbag_node.py _config:=<path/to/recorders.yaml>
  roslaunch vitulus_rosbag vitulus_rosbag.launch

Parameters
----------
  ~config (str) — absolute path to the recorders YAML config file (required)

Adding a recorder type
----------------------
  1.  Create a subclass of BagRecorder in src/vitulus_rosbag/recorders/.
  2.  Add an entry to recorders.yaml with 'type' pointing to the class.
  3.  No changes to this file are needed.
"""

import importlib
import os
import sys

import rospy
import yaml

from vitulus_rosbag.recorder_base import BagRecorder


def _load_class(dotted_path: str):
    """Import a Python class from a fully-qualified dotted path string.

    Example:  'vitulus_rosbag.recorders.d435_recorder.D435Recorder'
    """
    module_path, class_name = dotted_path.rsplit('.', 1)
    module = importlib.import_module(module_path)
    return getattr(module, class_name)


def main():
    rospy.init_node('vitulus_rosbag_node', anonymous=False)

    config_path = rospy.get_param('~config', '')
    if not config_path:
        rospy.logfatal('[vitulus_rosbag] Required parameter ~config is not set. Exiting.')
        sys.exit(1)

    try:
        with open(config_path, 'r') as fh:
            cfg = yaml.safe_load(fh)
    except Exception as exc:
        rospy.logfatal(f'[vitulus_rosbag] Cannot load config "{config_path}": {exc}')
        sys.exit(1)

    # '~' is expanded, so the default follows the robot user's home
    base_dir    = os.path.abspath(os.path.expanduser(cfg.get('rosbag_base_dir', '~/rosbags')))
    compression = cfg.get('compression', 'lz4')
    node_ns     = cfg.get('node_namespace', 'vitulus_rosbag')

    recorders = []
    for rec_cfg in cfg.get('recorders', []):
        cls_path = rec_cfg.get('type')
        if cls_path:
            try:
                cls = _load_class(cls_path)
            except Exception as exc:
                rospy.logerr(
                    f"[vitulus_rosbag] Cannot load class '{cls_path}': {exc}. "
                    "Falling back to BagRecorder."
                )
                cls = BagRecorder
        else:
            cls = BagRecorder

        try:
            recorder = cls(rec_cfg, base_dir, compression, node_ns)
            recorders.append(recorder)
        except Exception as exc:
            rospy.logerr(f"[vitulus_rosbag] Failed to initialise recorder "
                         f"'{rec_cfg.get('name', '?')}': {exc}")

    rospy.loginfo(f'[vitulus_rosbag] Running with {len(recorders)} recorder(s). '
                  f'Compression: {compression}. Base dir: {base_dir}')

    rospy.spin()

    # Graceful shutdown — close any open bag files
    for recorder in recorders:
        if recorder.is_recording():
            recorder.stop()


if __name__ == '__main__':
    main()
