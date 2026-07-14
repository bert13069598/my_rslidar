#!/usr/bin/env python3

import os
from datetime import datetime

import numpy as np
import rospy
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2


class BinSaver:
    def __init__(self):
        self.topic = rospy.get_param("~topic", "rslidar_points")
        self.output_dir = os.path.abspath(
            os.path.expanduser(rospy.get_param("~output_dir", "~/rslidar_bin"))
        )
        self.save_every_n = max(1, int(rospy.get_param("~save_every_n", 1)))
        self.received_count = 0
        self.saved_count = 0

        os.makedirs(self.output_dir, exist_ok=True)
        session_name = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.session_dir = os.path.join(self.output_dir, session_name)
        suffix = 1
        while os.path.exists(self.session_dir):
            self.session_dir = os.path.join(
                self.output_dir, "{}_{}".format(session_name, suffix)
            )
            suffix += 1
        os.makedirs(self.session_dir)
        rospy.Subscriber(self.topic, PointCloud2, self.callback, queue_size=10)
        rospy.loginfo(
            "Saving PointCloud2 frames from %s to %s (every %d frame(s))",
            self.topic,
            self.session_dir,
            self.save_every_n,
        )

    def callback(self, msg):
        self.received_count += 1
        if (self.received_count - 1) % self.save_every_n != 0:
            return

        field_names = {field.name for field in msg.fields}
        required_fields = ("x", "y", "z", "intensity")
        missing_fields = set(required_fields) - field_names
        if missing_fields:
            rospy.logerr_throttle(
                5.0, "Cannot save .bin: missing fields %s", sorted(missing_fields)
            )
            return

        points = np.asarray(
            list(
                point_cloud2.read_points(
                    msg, field_names=required_fields, skip_nans=False
                )
            ),
            dtype=np.float32,
        ).reshape(-1, 4)

        filename = "{:06d}.bin".format(self.saved_count)
        path = os.path.join(self.session_dir, filename)
        points.tofile(path)
        self.saved_count += 1
        rospy.loginfo_throttle(
            1.0, "Saved %d frame(s), latest: %s (%d points)",
            self.saved_count, path, len(points)
        )


if __name__ == "__main__":
    rospy.init_node("bin_saver_node")
    BinSaver()
    rospy.spin()
