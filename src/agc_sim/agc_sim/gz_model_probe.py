"""Receive named model existence evidence independently of Gazebo service replies."""

import importlib
import threading
import time


class ModelPoseProbe:
    def __init__(self, node, world, names):
        from gz.msgs10.pose_v_pb2 import Pose_V

        # EntityFactory can load the versioned pose_pb2 first. Pose_V then
        # resolves the package attribute without loading the unversioned module,
        # which the Jazzy protobuf C++ runtime needs for the repeated Pose field.
        importlib.import_module('gz.msgs.pose_pb2')

        self._names = frozenset(names)
        self._seen = {}
        self._lock = threading.Lock()
        self._topic = f'/world/{world}/dynamic_pose/info'
        node.subscribe(Pose_V, self._topic, self._observe)

    def close(self, node):
        """Stop the transport callback without retaining its owning node."""
        if self._topic is not None:
            node.unsubscribe(self._topic)
            self._topic = None

    def _observe(self, msg):
        observed = time.monotonic()
        with self._lock:
            for pose in msg.pose:
                if pose.id and pose.name in self._names:
                    self._seen[pose.name] = observed

    def present(self, name, *, since=None):
        now = time.monotonic()
        floor = now - 0.5
        if since is not None:
            floor = max(floor, since)
        with self._lock:
            return self._seen.get(name, float('-inf')) >= floor
