"""
BagRecorder — base class for all vitulus_rosbag recorder types.

Each recorder is independently controlled via three ROS topics:

  /<node_ns>/<name>/record    (std_msgs/Bool)    True = start, False = stop
  /<node_ns>/<name>/set_fps   (std_msgs/Float32) throttle rate in Hz (<= 0 = no throttle)
  /<node_ns>/<name>/status    (std_msgs/String)  latched status string at 1 Hz

Adding a new recorder type:
  1.  Create a subclass of BagRecorder in src/vitulus_rosbag/recorders/.
  2.  Add an entry in config/recorders.yaml (set 'type' to the dotted class path).
  3.  No other changes needed — the node loads recorders dynamically.
"""

import os
import threading
from datetime import datetime

import rospy
import rosbag
from std_msgs.msg import Bool, Float32, String


def throttle_allows(last, now, fps) -> bool:
    """FPS throttle of one topic: may a message received at ``now`` be written?

    last : time of the last written message of the topic (rospy.Time) or None
    now  : receive time of this message (rospy.Time)
    fps  : limit in Hz; ``fps <= 0`` = no limit (every message is written)

    With a limit, a message closer than 1/fps after the last written one is
    dropped.  Time going back (sim time reset, bag loop) never blocks writing.
    """
    if fps <= 0.0 or last is None:
        return True
    dt = (now - last).to_sec()
    return dt < 0.0 or dt >= 1.0 / fps


class BagRecorder:
    """Generic, config-driven rosbag recorder.

    All recording state is guarded by a single reentrant lock to keep the
    implementation simple.  Writing serialised (raw) messages avoids the
    overhead of full deserialisation — the same approach rosbag uses internally.
    """

    def __init__(self, config: dict, base_dir: str, compression: str, node_ns: str):
        """
        Parameters
        ----------
        config      : dict  — single recorder entry from recorders.yaml
        base_dir    : str   — root directory for all rosbag output
        compression : str   — 'lz4', 'bz2', or 'none'
        node_ns     : str   — ROS namespace prefix for control topics
        """
        self.name = config['name']
        self.description = config.get('description', self.name)
        self.subdir = config.get('subdir', self.name)
        self.topics = list(config['topics'])
        self.fps = float(config.get('default_fps', 1.0))
        self.compression = compression

        self.output_dir = os.path.join(base_dir, self.subdir)
        os.makedirs(self.output_dir, exist_ok=True)

        self._lock = threading.Lock()
        self._bag = None                 # open rosbag.Bag or None
        self._recording = False
        self._subscribers = []           # active rospy.Subscriber list
        self._last_written = {}          # topic -> rospy.Time of last written msg

        # --- ROS interface ---------------------------------------------------
        ns = f"{node_ns}/{self.name}"
        rospy.Subscriber(f"{ns}/record",  Bool,   self._cb_record,  queue_size=1)
        rospy.Subscriber(f"{ns}/set_fps", Float32, self._cb_set_fps, queue_size=1)
        self._pub_status = rospy.Publisher(
            f"{ns}/status", String, queue_size=1, latch=True
        )
        rospy.Timer(rospy.Duration(1.0), self._publish_status)

        rospy.loginfo(f"[vitulus_rosbag/{self.name}] initialised  →  {self.output_dir}")

    # ---------------------------------------------------------------------- #
    # Public API                                                               #
    # ---------------------------------------------------------------------- #

    def start(self):
        """Open a new bag file and subscribe to all configured topics."""
        with self._lock:
            if self._recording:
                rospy.logwarn(f"[vitulus_rosbag/{self.name}] already recording — ignoring start")
                return

            ts = datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
            bag_path = os.path.join(self.output_dir, f"{self.name}_{ts}.bag")

            try:
                self._bag = rosbag.Bag(
                    bag_path, 'w',
                    compression=self._compression_constant()
                )
            except Exception as exc:
                rospy.logerr(f"[vitulus_rosbag/{self.name}] cannot open bag '{bag_path}': {exc}")
                return

            self._recording = True
            self._last_written = {}

        # Subscribe outside the lock — rospy.Subscriber itself is thread-safe
        self._attach_subscribers()
        rospy.loginfo(f"[vitulus_rosbag/{self.name}] recording started  →  {bag_path}")

    def stop(self):
        """Unsubscribe from all topics and close the bag file."""
        subs_snapshot = []
        with self._lock:
            if not self._recording:
                return
            self._recording = False
            subs_snapshot = self._subscribers[:]
            self._subscribers = []

        # Unregister outside the lock to avoid potential callback deadlock
        for sub in subs_snapshot:
            try:
                sub.unregister()
            except Exception:
                pass

        with self._lock:
            if self._bag is not None:
                try:
                    self._bag.close()
                except Exception as exc:
                    rospy.logerr(f"[vitulus_rosbag/{self.name}] error closing bag: {exc}")
                self._bag = None

        rospy.loginfo(f"[vitulus_rosbag/{self.name}] recording stopped")

    def is_recording(self) -> bool:
        return self._recording

    # ---------------------------------------------------------------------- #
    # ROS callbacks                                                            #
    # ---------------------------------------------------------------------- #

    def _cb_record(self, msg: Bool):
        if msg.data:
            self.start()
        else:
            self.stop()

    def _cb_set_fps(self, msg: Float32):
        value = float(msg.data)
        # <= 0 = no throttle; a positive value keeps the old 0.1 Hz floor
        self.fps = 0.0 if value <= 0.0 else max(0.1, value)
        rospy.loginfo(f"[vitulus_rosbag/{self.name}] FPS set to {self._fps_text()}")

    def _fps_text(self) -> str:
        return "unlimited" if self.fps <= 0.0 else f"{self.fps:.1f}"

    def _publish_status(self, _event):
        with self._lock:
            if self._recording and self._bag is not None:
                bag_name = os.path.basename(self._bag.filename)
                status = f"recording | fps={self._fps_text()} | {bag_name}"
            else:
                status = "idle"
        self._pub_status.publish(status)

    # ---------------------------------------------------------------------- #
    # Internal helpers                                                         #
    # ---------------------------------------------------------------------- #

    def _attach_subscribers(self):
        """Create one AnyMsg subscriber per configured topic."""
        for topic in self.topics:
            sub = rospy.Subscriber(
                topic,
                rospy.AnyMsg,
                lambda msg, t=topic: self._msg_cb(msg, t),
                queue_size=5,
            )
            with self._lock:
                if self._recording:
                    self._subscribers.append(sub)
                else:
                    # stop() was called before we got the lock
                    sub.unregister()

    def _msg_cb(self, msg, topic: str):
        """Write one incoming message to the bag, respecting the FPS limit."""
        now = rospy.Time.now()
        with self._lock:
            if not self._recording or self._bag is None:
                return

            # FPS throttle ------------------------------------------------
            if not throttle_allows(self._last_written.get(topic), now, self.fps):
                return
            self._last_written[topic] = now

            # Write raw serialised bytes — no deserialisation needed ---------
            try:
                hdr = msg._connection_header
                self._bag.write(
                    topic,
                    (hdr['type'], msg._buff, hdr['md5sum'], None, None),
                    now,
                    raw=True,
                )
            except Exception as exc:
                rospy.logerr(
                    f"[vitulus_rosbag/{self.name}] write error on '{topic}': {exc}"
                )

    def _compression_constant(self):
        mapping = {
            'lz4':  rosbag.Compression.LZ4,
            'bz2':  rosbag.Compression.BZ2,
            'none': rosbag.Compression.NONE,
        }
        return mapping.get(self.compression.lower(), rosbag.Compression.LZ4)
