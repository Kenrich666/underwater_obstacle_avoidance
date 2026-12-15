"""ROS display of planner snapshots in a north-up, vehicle-centred view."""
from collections import deque
import math

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import Point, TransformStamped, Vector3
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Header, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


class NavigationView:
    def __init__(self):
        self.maps = rospy.Publisher("~map", OccupancyGrid, queue_size=1)
        self.markers = rospy.Publisher("~markers", MarkerArray, queue_size=1)
        self.tf = tf2_ros.TransformBroadcaster()
        self.trail = deque(maxlen=1200)
        self.last = -math.inf

    def publish(self, row, grid, planner, path):
        now, z = row["time"], row["depth"]
        xy = np.array(row["position"][:2])
        if now < self.last:
            self.trail.clear()
        self.last = now
        if not self.trail or np.linalg.norm(xy - self.trail[-1]) > 0.2:
            self.trail.append(xy)
        header = Header(stamp=rospy.Time.from_sec(now), frame_id="world")
        tf = TransformStamped(header=header, child_frame_id="navigation_center")
        tf.transform.translation = Vector3(*xy, z)
        tf.transform.rotation.w = 1
        self.tf.sendTransform(tf)

        if self.maps.get_num_connections():
            if planner and planner.map_masks is not None:
                center, unknown, hazard = planner.map_masks
                data = np.where(hazard, 100, np.where(unknown, -1, 0))
            elif planner:
                center = xy
                data = np.full(grid.hits.shape, -1)
            else:
                # Baseline only stores hits. Crop to the same local extent.
                cell = grid.cells(xy)
                center = (cell - grid.offset) * grid.step
                x, y = cell
                data = np.full((161, 161), -1)
                iy, ix = np.nonzero(grid.hits)
                dx, dy = ix - x, iy - y
                keep = (abs(dx) <= 80) & (abs(dy) <= 80)
                data[dy[keep] + 80, dx[keep] + 80] = 100
            msg = OccupancyGrid(header=header)
            msg.info.resolution = grid.step
            msg.info.height, msg.info.width = data.shape
            origin = center - grid.step * msg.info.width / 2
            msg.info.origin.position = Point(*origin, z)
            msg.info.origin.orientation.w = 1
            msg.data = data.ravel().tolist()
            self.maps.publish(msg)

        if not self.markers.get_num_connections():
            return
        batch = MarkerArray([Marker(header=header, action=Marker.DELETEALL)])

        def draw(name, points, rgb, width, height, kind=Marker.LINE_STRIP, idx=0):
            if kind == Marker.LINE_STRIP and len(points) < 2:
                return
            m = Marker(header=header, ns=name, id=idx, type=kind)
            m.pose.orientation.w = 1
            m.color = ColorRGBA(*rgb, 1)
            m.scale = Vector3(width, width, width)
            m.points = [Point(*p, z + height) for p in points]
            batch.markers.append(m)
            return m

        angles = np.linspace(0, 2 * math.pi, 49)
        circle = np.column_stack((np.cos(angles), np.sin(angles)))
        blue, orange, green = (0.04, .32, .92), (1, .42, .02), (0, .65, .31)
        draw("Trail", self.trail, blue, .12, .11)
        if row["target"] is not None:
            draw("Goal", row["target"] + .6 * circle, orange, .18, .16)
        if row["mode"] in ("TRACK", "TURN", "SCAN", "BRAKE", "BLOCKED"):
            if planner:
                selected = planner.report.get("selected")
                for i, (route, centers, radii) in enumerate(planner.candidates):
                    if i != selected:
                        draw("Candidates", route, orange, .09, .05, idx=i)
                        continue
                    for j in range(0, len(centers), 5):
                        draw("Channel", centers[j] + radii[j] * circle,
                             (0, .65, .72), .04, .08, idx=j)
                    if row["mode"] == "TRACK":
                        detail = planner.report["branches"][i]
                        draw("Prediction", [xy] + detail["trajectory"],
                             (1, .05, .35), .18, .72)
                if row["mode"] == "SCAN" and planner.scan:
                    a = planner.scan[0]
                    draw("Scan", [xy, xy + 7 * np.array([math.cos(a), math.sin(a)])],
                         orange, .18, .23, Marker.ARROW)
            draw("Route", path, green, .17, .14)
        if planner:
            draw("Footprint", xy + grid.radius * circle, blue, .075, .18)
        yaw = row["yaw"]
        arrow = draw("Heading", [xy, xy + 2 * np.array([math.cos(yaw), math.sin(yaw)])],
                     blue, .22, .24, Marker.ARROW)
        arrow.scale.y = .75
        label = draw("State", [], (.13, .08, .38), .65, 0, Marker.TEXT_VIEW_FACING)
        label.pose.position = Point(xy[0], xy[1] + 2.6, z + .5)
        label.text = row["mode"]
        self.markers.publish(batch)
