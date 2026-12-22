#!/usr/bin/env python3
"""Online fixed-depth navigation, ENU RexROV2 simulation only."""

import json
import math
import numpy as np
import rospy
import tf2_ros
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import PoseStamped, Twist
from marine_acoustic_msgs.msg import ProjectedSonarImage
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String
from underwater_obstacle_avoidance.msg import Phase0Goal
from uoa_core.adapters import state_from_message, goal_from_message, vector
from uoa_core.navigation_view import NavigationView
from uoa_core.research_map import Survey
from uoa_core.branch_planner import BranchPlanner
from uoa_core.contracts import TaskGoal
from uoa_core.navigation import CourseMap, follow, sonar_hits
from uoa_core.validation import validate_task_goal


class Navigator:
    def __init__(self):
        self.depth = rospy.get_param("~depth", -76.0)
        self.cruise = rospy.get_param("~cruise", 0.95)
        if not (-100 < self.depth < 0 and 0 < self.cruise <= 1.0):
            raise ValueError("invalid work depth or cruise speed")
        self.planner = rospy.get_param("~planner", "hierarchical")
        if self.planner not in ("hierarchical", "baseline"):
            raise ValueError("Unknown planner")
        self.clear_after = rospy.get_param("~clear_after", 1)
        if self.clear_after not in (1, 2, 3):
            raise ValueError("clear_after must be 1, 2 or 3")
        self.near_peak = rospy.get_param("~near_peak", False)
        self.guard_returns = rospy.get_param("~guard_returns", True)
        self.recover_branch = rospy.get_param("~recover_branch", True)
        self.research = (
            BranchPlanner(recover=self.recover_branch) if self.planner == "hierarchical" else None
        )
        self.grid = self.new_survey() if self.research else CourseMap()
        self.goal = self.odom = self.ping = None
        self.last_ping = self.last_plan = -math.inf
        self.sonar_heading = 0.0
        self.path = []
        self.revision = None
        self.stable = None
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf)
        self.cmd = rospy.Publisher("/rexrov2/cmd_vel", Twist, queue_size=1)
        self.view = NavigationView()
        self.plan_pub = rospy.Publisher("~path", Path, queue_size=1)
        self.obstacles = rospy.Publisher("~obstacles", String, queue_size=1, latch=True)
        self.report = rospy.Publisher("~report", String, queue_size=1)
        rospy.Subscriber("/rexrov2/pose_gt", Odometry, self.on_odom, queue_size=1)
        rospy.Subscriber(
            "/rexrov2/blueview_p900/sonar_image_raw",
            ProjectedSonarImage,
            self.on_ping,
            queue_size=1,
            buff_size=2000000,
        )
        rospy.Subscriber("/phase0_input_monitor/goal", Phase0Goal, self.on_goal)
        rospy.Subscriber("/phase0_input_monitor/cancel", String, self.cancel)
        rospy.on_shutdown(lambda: self.cmd.publish(Twist()))

    def new_survey(self):
        return Survey(
            self.depth,
            clear_after=self.clear_after,
            guard_returns=self.guard_returns,
            near_peak=self.near_peak,
        )

    def publish_plan(self):
        if self.plan_pub.get_num_connections():
            plan = Path()
            plan.header.frame_id = "world"
            plan.header.stamp = rospy.Time.now()
            for x, y in self.path:
                p = PoseStamped()
                p.header = plan.header
                p.pose.position.x, p.pose.position.y, p.pose.position.z = x, y, self.depth
                p.pose.orientation.w = 1.0
                plan.poses.append(p)
            self.plan_pub.publish(plan)

    def on_goal(self, msg):
        goal = TaskGoal(**goal_from_message(msg))
        if validate_task_goal(goal, "world").valid and not goal.require_heading:
            self.goal = goal
        else:
            rospy.logwarn("Expected a planar ENU goal without final heading")

    def cancel(self, msg):
        if self.goal and self.goal.goal_id == msg.data:
            self.goal = None

    def on_odom(self, msg):
        try:
            state = state_from_message(msg, dict(map_frame="world", base_frame="rexrov2/base_link"))
            self.odom = msg.header.stamp.to_sec(), state
        except ValueError as exc:
            rospy.logwarn_throttle(2.0, str(exc))
            self.odom = None

    def on_ping(self, msg):
        self.ping = msg

    def update_map(self, now, xy):
        m = self.ping
        if m is None:
            return
        stamp = m.header.stamp.to_sec()
        if stamp <= self.last_ping or not 0 <= now - stamp <= 0.5:
            return
        try:
            if (
                m.header.frame_id != "blueview_p900_forward_sonar_optical_link"
                or m.image.dtype != 0
                or m.image.beam_count != 512
                or len(m.beam_directions) != 512
            ):
                raise ValueError("Check NPS frame, image type and beam_directions patch")
            tf = self.tf.lookup_transform("world", "blueview_p900_link", m.header.stamp).transform
            q = tf.rotation
            rot = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(np.eye(3)).T
            angles = np.array([math.atan2(d.y, d.x) for d in m.beam_directions])
            ping = (
                np.frombuffer(m.image.data, np.uint8).reshape(-1, 512),
                np.asarray(m.ranges),
                angles,
                vector(tf.translation),
                rot,
            )
            if self.research:
                if not self.grid.observe(stamp, xy, *ping):
                    return
            else:
                self.grid.observe(sonar_hits(*ping))
            self.last_ping = stamp
            self.sonar_heading = math.atan2(rot[1, 0], rot[0, 0])
        except (tf2_ros.TransformException, ValueError) as exc:
            rospy.logwarn_throttle(2.0, str(exc))

    def decide(self, now, state, goal, cmd):
        x, y, z = state["position"]
        xy = np.array([x, y])
        cmd.linear.z = float(np.clip(0.85 * (self.depth - z), -0.55, 0.55))
        if abs(self.depth - z) > 0.15 or abs(state["world_linear"][2]) > 0.15:
            return "DEPTH"
        self.update_map(now, xy)
        if not 0 <= now - self.last_ping <= 0.5:
            return "WAIT_SONAR"
        distance = math.dist(xy, goal.center_xy)
        if distance <= goal.r_success * 0.75:
            if (
                math.hypot(*state["world_linear"][:2]) < 0.07
                and abs(state["world_angular"][2]) < 0.06
            ):
                if self.stable is None:
                    self.stable = now
                if now - self.stable >= 1.0:
                    return "ARRIVED"
            else:
                self.stable = None
            return "SETTLE"
        self.stable = None
        if self.research:
            if now - self.last_plan >= 0.17 or self.grid.accepted != self.revision:
                self.action = self.research.decide(
                    self.grid,
                    now,
                    xy,
                    np.array(goal.center_xy),
                    state["yaw"],
                    state["horizontal_forward"],
                    state["world_angular"][2],
                    self.cruise,
                )
                self.revision = self.grid.accepted
                self.last_plan = now
                self.path = self.research.path
                self.publish_plan()
                self.obstacles.publish(json.dumps(self.grid.coordinates(self.grid.hits).tolist()))
            cmd.linear.x, cmd.angular.z, mode = self.action
            return mode
        if now - self.last_plan >= 0.4:
            self.path = self.grid.route(xy, goal.center_xy)
            self.last_plan = now
            self.publish_plan()
            cells = np.argwhere(self.grid.hits)[:, ::-1]
            self.obstacles.publish(
                json.dumps(((cells - self.grid.offset) * self.grid.step).tolist())
            )
        if not self.path:
            return "NO_ROUTE"
        v, w, mode = follow(
            self.grid,
            self.path,
            xy,
            state["yaw"],
            state["horizontal_forward"],
            self.sonar_heading,
            self.cruise,
        )
        cmd.linear.x, cmd.angular.z = v, w
        return mode

    def run(self):
        rate = rospy.Rate(25)
        previous = None
        last_report = -math.inf
        while not rospy.is_shutdown():
            now = rospy.get_time()
            cmd = Twist()
            goal, odom = self.goal, self.odom
            if self.research and self.last_ping > now:
                # Never carry geometry or a cached command across a world reset.
                self.grid = self.new_survey()
                self.research = BranchPlanner(recover=self.recover_branch)
                self.last_ping = self.last_plan = -math.inf
                self.stable = None
            if previous != goal:
                self.stable = None
                self.last_plan = -math.inf
                previous = goal
                if self.research:
                    self.research = BranchPlanner(recover=self.recover_branch)
            if not goal:
                mode = "IDLE"
            elif not self.cmd.get_num_connections():
                mode = "WAIT_PID"
            elif not odom or not 0 <= now - odom[0] <= 0.2:
                mode = "WAIT_ODOM"
            else:
                mode = self.decide(now, odom[1], goal, cmd)
            # A long search or a replacement goal invalidates this decision.
            end = rospy.get_time()
            if goal != self.goal or (odom and end - odom[0] > 0.2):
                mode, cmd = "RETRY", Twist()
            elif mode in ("TRACK", "TURN", "SCAN") and end - self.last_ping > 0.5:
                cmd.linear.x = cmd.angular.z = 0.0
                mode = "WAIT_SONAR"
            if mode in (
                "RETRY",
                "DEPTH",
                "WAIT_ODOM",
                "WAIT_SONAR",
                "WAIT_PID",
                "IDLE",
                "SETTLE",
                "ARRIVED",
            ):
                self.last_plan = -math.inf
            if mode not in ("SETTLE", "ARRIVED"):
                self.stable = None
            if mode not in ("TRACK", "TURN", "SCAN", "DEPTH") and abs(cmd.linear.z) < 0.08:
                cmd.linear.z = 0.0
            self.cmd.publish(cmd)
            if odom and now - last_report >= 0.2:
                s = odom[1]
                row = dict(
                    time=now,
                    mode=mode,
                    planner=self.planner,
                    clear_after=self.clear_after if self.research else None,
                    recover_branch=self.recover_branch if self.research else None,
                    guard_returns=self.guard_returns if self.research else None,
                    near_peak=self.near_peak if self.research else None,
                    withheld=self.grid.guarded if self.research else None,
                    decision=self.research.report if self.research else None,
                    position=s["position"],
                    yaw=s["yaw"],
                    velocity=s["world_linear"],
                    yaw_rate=s["world_angular"][2],
                    cmd=[cmd.linear.x, cmd.linear.z, cmd.angular.z],
                    target=goal.center_xy if goal else None,
                    depth=self.depth,
                    age=now - self.last_ping if math.isfinite(self.last_ping) else None,
                    cells=int(self.grid.hits.sum()),
                    goal=goal.goal_id if goal else None,
                )
                self.report.publish(json.dumps(row))
                try:
                    self.view.publish(row, self.grid, self.research, self.path)
                except Exception as error:
                    rospy.logwarn_throttle(5, "Navigation display: %s" % error)
                rospy.loginfo(
                    "%.2f %s xyz %.2f %.2f %.2f yaw %.2f cmd %.2f %.2f cells %d",
                    now,
                    mode,
                    *s["position"],
                    s["yaw"],
                    cmd.linear.x,
                    cmd.angular.z,
                    row["cells"],
                )
                last_report = now
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("navigator")
    try:
        Navigator().run()
    except rospy.ROSInterruptException:
        pass
