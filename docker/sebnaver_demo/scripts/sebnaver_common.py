"""Helpers shared by the closed-loop test and the planning benchmark."""
import math

import numpy as np


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Terrain:
    """Mean height of the global cloud on a 0.1 m grid."""

    def __init__(self, cloud_msg, res=0.1):
        step = cloud_msg.point_step // 4
        pts = np.frombuffer(cloud_msg.data, np.float32).reshape(-1, step)[:, :3]
        self.res = res
        self.low = pts[:, :2].min(axis=0)
        idx = ((pts[:, :2] - self.low) / res).astype(int)
        shape = idx.max(axis=0) + 1
        flat = idx[:, 0] * shape[1] + idx[:, 1]
        count = np.bincount(flat, minlength=shape[0] * shape[1])
        total = np.bincount(flat, weights=pts[:, 2], minlength=shape[0] * shape[1])
        with np.errstate(invalid="ignore"):
            self.z = (total / count).reshape(shape)

    def height(self, x, y):
        i, j = ((np.array([x, y]) - self.low) / self.res).astype(int)
        i = min(max(i, 0), self.z.shape[0] - 1)
        j = min(max(j, 0), self.z.shape[1] - 1)
        return float(self.z[i, j])


class SdfMap:
    """Signed distance layer published by terrain_analyzer (index 0 at the largest x, y)."""

    def __init__(self, msg):
        self.res = msg.info.pos_resolution
        self.length = np.array([msg.info.length_x, msg.info.length_y])
        self.center = np.array([msg.info.pose.position.x, msg.info.pose.position.y])
        self.ready = "sdf_cpu" in msg.layers
        if self.ready:
            data = np.array(msg.data[msg.layers.index("sdf_cpu")].data, np.float32)
            rows = int(round(self.length[0] / self.res))
            self.grid = data.reshape(-1, rows).T

    def value(self, x, y):
        idx = np.floor((0.5 * self.length + self.center - np.array([x, y])) / self.res).astype(int)
        if (idx < 0).any() or idx[0] >= self.grid.shape[0] or idx[1] >= self.grid.shape[1]:
            return -1.0
        return float(self.grid[idx[0], idx[1]])


def trajectory_stats(msg, dt=0.01):
    """Duration, horizontal length, number of gear shifts and end point of a DPtrajContainer."""
    duration = 0.0
    points = []
    for segment in msg.traj_container:
        base_s = 0.0
        for piece in segment.trajs:
            t = np.append(np.arange(0.0, piece.dt, dt), piece.dt)
            s = np.polyval(piece.coef_s, t) - base_s
            points.append(np.stack([np.polyval(piece.coef_x, s), np.polyval(piece.coef_y, s)], 1))
            duration += piece.dt
            base_s += piece.ds
    path = np.concatenate(points)
    length = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
    return duration, length, len(msg.traj_container) - 1, path


def segment_speeds(msg, dt=0.01):
    """Largest horizontal speed [m/s] of each forward or backward segment."""
    speeds = []
    for segment in msg.traj_container:
        base_s = 0.0
        top = 0.0
        for piece in segment.trajs:
            t = np.append(np.arange(0.0, piece.dt, dt), piece.dt)
            s = np.polyval(piece.coef_s, t) - base_s
            tangent = np.hypot(np.polyval(np.polyder(np.array(piece.coef_x)), s),
                               np.polyval(np.polyder(np.array(piece.coef_y)), s))
            rate = np.polyval(np.polyder(np.array(piece.coef_s)), t)
            top = max(top, float(np.abs(tangent * rate).max()))
            base_s += piece.ds
        speeds.append(top)
    return speeds
