#!/usr/bin/env python3
"""Closed loop: send random reachable goals one after the other and measure the arrival."""
import argparse
import csv
import math

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from mpc_controller.msg import DPtrajContainer, desiredState
from nav_msgs.msg import Odometry
from se2_grid_msgs.msg import SE2Grid
from sebnaver_common import SdfMap, trajectory_stats, wrap


class NavTest:
    def __init__(self):
        self.pose = None
        self.odom_count = 0
        self.sdf_msg = None
        self.traj = None
        self.errors = []
        rospy.Subscriber("/car_0/odometry", Odometry, self.on_odom, queue_size=100)
        rospy.Subscriber("/car_0_terrain_analyzer/sdf_map", SE2Grid, self.on_sdf, queue_size=1)
        rospy.Subscriber("/planner/dptrajectory", DPtrajContainer, self.on_traj, queue_size=5)
        rospy.Subscriber("/desired_state", desiredState, self.on_state, queue_size=50)
        self.goal_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y, yaw])
        self.odom_count += 1

    def on_sdf(self, msg):
        self.sdf_msg = msg

    def on_traj(self, msg):
        self.traj = msg

    def on_state(self, msg):
        self.errors.append(msg.tkerror)

    def free_goal(self, rng):
        sdf = SdfMap(self.sdf_msg)
        for _ in range(500):
            dist, angle = rng.uniform(2.5, 4.5), rng.uniform(-math.pi, math.pi)
            xy = self.pose[:2] + dist * np.array([math.cos(angle), math.sin(angle)])
            if np.abs(xy).max() < 9 and sdf.value(*xy) > 0.3:
                return np.append(xy, rng.uniform(-math.pi, math.pi))
        return None

    def go(self, goal):
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.pose.position.x, msg.pose.position.y = goal[:2]
        msg.pose.orientation.z = math.sin(goal[2] / 2)
        msg.pose.orientation.w = math.cos(goal[2] / 2)
        self.traj = None
        self.goal_pub.publish(msg)
        end = rospy.Time.now() + rospy.Duration(5)
        while self.traj is None and rospy.Time.now() < end and not rospy.is_shutdown():
            rospy.sleep(0.01)
        if self.traj is None:
            return None
        duration, length, shifts, _path = trajectory_stats(self.traj)
        self.errors = []
        count, begin = self.odom_count, rospy.Time.now()
        rospy.sleep(duration + 1.5)
        rate = (self.odom_count - count) / (rospy.Time.now() - begin).to_sec()
        errors = self.errors
        return duration, length, shifts, float(np.mean(errors)), float(np.max(errors)), rate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--goals", type=int, default=10)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--csv", required=True)
    args = parser.parse_args()
    rospy.init_node("nav_test")
    rng = np.random.default_rng(args.seed)
    test = NavTest()
    end = rospy.Time.now() + rospy.Duration(60)
    while (test.pose is None or test.sdf_msg is None) and rospy.Time.now() < end:
        rospy.sleep(0.1)
    rospy.sleep(3)
    rows = []
    for number in range(args.goals):
        rospy.sleep(1.0)
        goal = test.free_goal(rng)
        result = None if goal is None else test.go(goal)
        if result is None:
            rows.append([number, *(goal if goal is not None else [""] * 3)] + [""] * 8)
            print("[nav] goal %d: %s, no trajectory" % (number, goal))
            continue
        err = float(np.linalg.norm(test.pose[:2] - goal[:2]))
        yaw_err = abs(wrap(test.pose[2] - goal[2]))
        rows.append([number, *goal, err, yaw_err, *result])
        print("[nav] goal %d (%.2f, %.2f, %.2f): final error %.3f m %.3f rad, Tf %.2f s, length %.2f m, "
              "%d gear shifts, tracking error mean %.3f max %.3f m, odometry %.0f Hz"
              % ((number, *goal, err, yaw_err) + result))
    with open(args.csv, "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["goal", "gx", "gy", "gyaw", "final_err_m", "final_yaw_err", "Tf_s", "length_m",
                         "gear_shifts", "track_mean_m", "track_max_m", "odom_hz"])
        writer.writerows(rows)


if __name__ == "__main__":
    main()
