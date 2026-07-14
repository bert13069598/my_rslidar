#!/usr/bin/env python3

import glob
import os

import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


def find_bin_files(input_dir):
    input_dir = os.path.abspath(os.path.expanduser(input_dir))
    files = sorted(glob.glob(os.path.join(input_dir, "*.bin")))
    if files:
        return files

    session_dirs = sorted(
        path
        for path in glob.glob(os.path.join(input_dir, "*"))
        if os.path.isdir(path) and glob.glob(os.path.join(path, "*.bin"))
    )
    if not session_dirs:
        return []
    return sorted(glob.glob(os.path.join(session_dirs[-1], "*.bin")))


def make_point_cloud(points, frame_id):
    header = Header(stamp=rospy.Time.now(), frame_id=frame_id)
    fields = [
        PointField("x", 0, PointField.FLOAT32, 1),
        PointField("y", 4, PointField.FLOAT32, 1),
        PointField("z", 8, PointField.FLOAT32, 1),
        PointField("intensity", 12, PointField.FLOAT32, 1),
    ]
    return PointCloud2(
        header=header,
        height=1,
        width=len(points),
        fields=fields,
        is_bigendian=False,
        point_step=16,
        row_step=len(points) * 16,
        data=points.tobytes(),
        is_dense=bool(np.isfinite(points[:, :3]).all()),
    )


def main():
    rospy.init_node("bin_loader_node")
    input_dir = rospy.get_param("~input_dir", "/lidar_ws/rslidar_bin")
    topic = rospy.get_param("~topic", "filter_points")
    frame_id = rospy.get_param("~frame_id", "rslidar")
    rate_hz = max(0.1, float(rospy.get_param("~rate", 10.0)))
    loop = bool(rospy.get_param("~loop", False))

    files = find_bin_files(input_dir)
    if not files:
        rospy.logfatal("No .bin files found under %s", input_dir)
        return

    publisher = rospy.Publisher(topic, PointCloud2, queue_size=1, latch=True)
    rate = rospy.Rate(rate_hz)
    rospy.loginfo("Loading %d frame(s) from %s", len(files), os.path.dirname(files[0]))

    while not rospy.is_shutdown():
        for path in files:
            if rospy.is_shutdown():
                return
            points = np.fromfile(path, dtype=np.float32)
            if points.size % 4 != 0:
                rospy.logwarn("Skipping invalid BIN file: %s", path)
                continue
            points = points.reshape(-1, 4)
            publisher.publish(make_point_cloud(points, frame_id))
            rospy.loginfo_throttle(1.0, "Showing %s (%d points)", path, len(points))
            rate.sleep()
        if not loop:
            rospy.loginfo("Playback finished; keeping the last frame visible")
            rospy.spin()
            return


if __name__ == "__main__":
    main()
