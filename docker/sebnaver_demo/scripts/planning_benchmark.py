#!/usr/bin/env python3
"""Random start/goal pairs for the SEB-Naver planner (Table II of the paper).

The robot is placed at each start by publishing its odometry; the upstream lidar simulator,
GPU mapping and planner do the rest. With --known-map the mapping gets the whole terrain instead of
the simulated lidar. A pair counts when the start and the goal are free
(signed distance above the planner's safety margin) in the map that the planner receives.
"""
import argparse
import csv
import math
import os
import sys
import threading

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from mpc_controller.msg import DPtrajContainer
from nav_msgs.msg import Odometry
from se2_grid_msgs.msg import SE2Grid
from sebnaver_common import SdfMap, Terrain, segment_speeds, trajectory_stats
from sensor_msgs.msg import PointCloud2, PointField

MARGIN = 0.2  # safeMargin of planning.yaml


class Benchmark:
    def __init__(self, known_map=None):
        self.pose = None
        self.sdf_msg = None
        self.traj = None
        self.lock = threading.Lock()
        self.odom_pub = rospy.Publisher("/car_0/odometry", Odometry, queue_size=1)
        self.goal_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
        rospy.Subscriber("/car_0_terrain_analyzer/sdf_map", SE2Grid, self.on_sdf, queue_size=1)
        rospy.Subscriber("/planner/dptrajectory", DPtrajContainer, self.on_traj, queue_size=5)
        self.terrain = Terrain(rospy.wait_for_message("/global_cloud", PointCloud2, timeout=60))
        self.known = None
        if known_map is not None:
            self.known = self.known_cloud(known_map)
            self.cloud_pub = rospy.Publisher("/known_cloud", PointCloud2, queue_size=1)
            self.cloud_timer = rospy.Timer(rospy.Duration(0.2), self.publish_cloud)
        self.timer = rospy.Timer(rospy.Duration(0.02), self.publish_odom)

    def known_cloud(self, scale):
        """Cloud with the mean height, times scale, of every 0.1 m cell of the map."""
        self.terrain.z = self.terrain.z * scale
        i, j = np.nonzero(np.isfinite(self.terrain.z))
        xy = self.terrain.low + (np.stack([i, j], 1) + 0.5) * self.terrain.res
        pts = np.column_stack([xy, self.terrain.z[i, j]]).astype(np.float32)
        msg = PointCloud2()
        msg.header.frame_id = "map"
        msg.height, msg.width = 1, len(pts)
        msg.fields = [PointField(n, 4 * k, PointField.FLOAT32, 1) for k, n in enumerate("xyz")]
        msg.point_step, msg.row_step = 12, 12 * len(pts)
        msg.data = pts.tobytes()
        msg.is_dense = True
        return msg

    def publish_cloud(self, _event):
        if self.pose is not None:
            self.known.header.stamp = rospy.Time.now()
            self.cloud_pub.publish(self.known)

    def on_sdf(self, msg):
        self.sdf_msg = msg

    def on_traj(self, msg):
        with self.lock:
            self.traj = (rospy.Time.now().to_sec(), msg)

    def publish_odom(self, _event):
        if self.pose is None:
            return
        x, y, yaw = self.pose
        msg = Odometry()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.position.z = self.terrain.height(x, y) + 0.05
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        self.odom_pub.publish(msg)

    def map_at(self, start, settle=1.0):
        """Map received after the robot has been at the start for the settling time."""
        self.pose = start
        rospy.sleep(settle)
        self.sdf_msg = None
        end = rospy.Time.now() + rospy.Duration(5)
        while rospy.Time.now() < end and not rospy.is_shutdown():
            if self.sdf_msg is not None:
                sdf = SdfMap(self.sdf_msg)
                if sdf.ready and np.abs(sdf.center - start[:2]).max() < 0.2:
                    rospy.sleep(0.1)  # the planner gets the same message
                    return sdf
                self.sdf_msg = None
            rospy.sleep(0.01)
        return None

    def plan(self, goal, timeout=4.0):
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = rospy.Time.now()
        msg.pose.position.x, msg.pose.position.y = goal[:2]
        msg.pose.orientation.z = math.sin(goal[2] / 2)
        msg.pose.orientation.w = math.cos(goal[2] / 2)
        with self.lock:
            self.traj = None
        sent = rospy.Time.now().to_sec()
        self.goal_pub.publish(msg)
        while rospy.Time.now().to_sec() < sent + timeout and not rospy.is_shutdown():
            with self.lock:
                traj, self.traj = self.traj, None
            if traj is not None:
                stats = trajectory_stats(traj[1])
                if np.linalg.norm(stats[3][-1] - goal[:2]) < 0.05:
                    return traj[0] - sent, stats, segment_speeds(traj[1])
            rospy.sleep(0.005)
        return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pairs", type=int, default=200)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--timeout", type=float, default=4.0)
    parser.add_argument("--known-map", type=float, metavar="SCALE",
                        help="map the whole terrain, heights times SCALE, instead of the simulated lidar")
    parser.add_argument("--csv", required=True)
    args = parser.parse_args()

    rospy.init_node("planning_benchmark")
    rng = np.random.default_rng(args.seed)
    bench = Benchmark(args.known_map)
    rows = []
    rejected = 0
    while len(rows) < args.pairs and rejected < 20 * args.pairs and not rospy.is_shutdown():
        start = np.append(rng.uniform(-9, 9, 2), rng.uniform(-math.pi, math.pi))
        sdf = bench.map_at(start)
        if sdf is None or sdf.value(*start[:2]) <= MARGIN:
            rejected += 1
            continue
        goal = None
        for _ in range(100):
            dist, angle = rng.uniform(4, 9), rng.uniform(-math.pi, math.pi)
            xy = start[:2] + dist * np.array([math.cos(angle), math.sin(angle)])
            if np.abs(xy).max() < 9 and sdf.value(*xy) > MARGIN:
                goal = np.append(xy, rng.uniform(-math.pi, math.pi))
                break
        if goal is None:
            rejected += 1
            continue
        result = bench.plan(goal, args.timeout)
        row = [*np.round(start, 4), *np.round(goal, 4)]
        if result is None:
            rows.append(row + [0, "", "", "", "", ""])
        else:
            latency, (duration, length, shifts, _path), speeds = result
            rows.append(row + [1, round(latency, 4), round(duration, 4), round(length, 4), shifts,
                               " ".join("%.3f" % v for v in speeds)])
        if len(rows) % 20 == 0:
            done = sum(r[6] for r in rows)
            print("[planning] %d pairs, %d planned, %d starts rejected" % (len(rows), done, rejected))

    with open(args.csv, "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["sx", "sy", "syaw", "gx", "gy", "gyaw", "ok", "latency_s", "Tf_s",
                         "length_m", "gear_shifts", "segment_vmax"])
        writer.writerows(rows)
    print("[planning] finished: %d pairs, %d starts rejected" % (len(rows), rejected))
    # the timers of rospy cannot be joined: leave without waiting for them
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
