"""Convert one Noetic run into an immutable acquisition-time input for offline maps."""

import argparse
import json
from pathlib import Path

import numpy as np
import rosbag
import rospy
import tf2_ros
from geometry_msgs.msg import Quaternion, Vector3
from scipy.spatial.transform import Rotation

from layouts import mission_start

SONAR = "/rexrov2/blueview_p900/sonar_image_raw"


def extract(path, dest):
    transforms = tf2_ros.Buffer(rospy.Duration(1200), debug=False)
    poses, reports = [], []
    recent = {}
    with rosbag.Bag(str(path)) as bag:
        for topic, msg, _ in bag.read_messages(
            topics=["/tf", "/tf_static", "/rexrov2/pose_gt", "/navigator/report"],
            return_connection_header=False,
        ):
            if topic == "/navigator/report":
                reports.append(json.loads(msg.data))
            elif topic.endswith("pose_gt"):
                p = msg.pose.pose.position
                poses.append((msg.header.stamp.to_sec(), p.x, p.y, p.z))
            else:
                insert = (
                    transforms.set_transform_static
                    if topic == "/tf_static"
                    else transforms.set_transform
                )
                # Deserialize against installed geometry types, not rosbag's dynamic classes.
                for tf in msg.transforms:
                    key = (topic, tf.child_frame_id)
                    if recent.get(key) == tf.header.stamp:
                        continue
                    recent[key] = tf.header.stamp
                    tr = tf.transform
                    p, q = tr.translation, tr.rotation
                    tr.translation = Vector3(p.x, p.y, p.z)
                    tr.rotation = Quaternion(q.x, q.y, q.z, q.w)
                    insert(tf, "replay")
        start = reports[mission_start(reports)]["time"]
        end = next((r["time"] for r in reports if r["mode"] == "ARRIVED"), reports[-1]["time"])
        poses = np.array(sorted(poses))
        samples = []
        missed = 0
        previous = -np.inf
        for _, m, _ in bag.read_messages(topics=[SONAR]):
            stamp = m.header.stamp
            t = stamp.to_sec()
            if not start <= t <= end or t - previous < 0.15:
                continue
            if (
                m.header.frame_id != "blueview_p900_forward_sonar_optical_link"
                or m.image.dtype != 0
                or m.image.beam_count != 512
                or len(m.beam_directions) != 512
            ):
                raise ValueError("unexpected NPS sonar")
            try:
                tr = transforms.lookup_transform_core(
                    "world", "blueview_p900_link", stamp
                ).transform
            except tf2_ros.TransformException:
                missed += 1
                continue
            k = poses[:, 0].searchsorted(t)
            if not k or k >= len(poses) or poses[k, 0] - poses[k - 1, 0] > 0.15:
                missed += 1
                continue
            xyz = np.array([np.interp(t, poses[:, 0], col) for col in poses.T[1:]])
            p, q = tr.translation, tr.rotation
            rot = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(np.eye(3)).T
            angles = np.array([np.arctan2(d.y, d.x) for d in m.beam_directions])
            image = np.frombuffer(m.image.data, np.uint8).reshape(-1, 512)
            samples.append((t, xyz, image, m.ranges, angles, [p.x, p.y, p.z], rot))
            previous = t
    if not samples:
        raise ValueError(f"No synchronized frames ({missed} missing transforms/poses)")
    data = dict(zip(("time", "xyz", "image", "ranges", "angles", "origin", "rot"), zip(*samples)))
    print(
        path,
        len(samples),
        "frames,",
        missed,
        "missing,",
        sum(not x.any() for x in data["image"]),
        "zero",
    )
    with dest.open("xb") as stream:
        np.savez_compressed(stream, **data)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", type=Path, nargs="+")
    for bag in parser.parse_args().bags:
        extract(bag, bag.with_suffix(".npz"))
