import cmath
import math

import numpy as np

from .geometry import to_local, wrap


def dominant_axis(points, max_gap=0.6):
    if len(points) < 10:
        return 0.0, 0.0
    d = np.diff(points, axis=0)
    length = np.hypot(d[:, 0], d[:, 1])
    keep = (length > 0.03) & (length < max_gap)
    if keep.sum() < 5:
        return 0.0, 0.0
    vote = np.sum(length[keep]*np.exp(4j*np.arctan2(d[keep, 1], d[keep, 0])))
    return cmath.phase(vote)/4, abs(vote)/length[keep].sum()


class AisleFollower:
    def __init__(self, vehicle, cfg):
        self.vehicle, self.cfg = vehicle, cfg
        self.axis = None
        self.mode, self.turn_goal = "follow", None

    def aisle_heading(self, yaw):
        k = round((yaw - self.axis)/(math.pi/2))
        return wrap(self.axis + k*math.pi/2)

    def update(self, points, yaw):
        cfg, vehicle = self.cfg, self.vehicle
        angle, confidence = dominant_axis(points)
        if confidence > 0.25:
            sample = cmath.exp(4j*(yaw + angle))
            self.axis = (cmath.phase(sample)/4 if self.axis is None else
                         cmath.phase(cmath.exp(4j*self.axis)*0.85 + sample*0.15)/4)
        if self.axis is None:
            return 0.0, 0.0
        heading = self.aisle_heading(yaw)
        relative = wrap(heading - yaw)
        local = to_local((0.0, 0.0, relative), points)
        x, y = local[:, 0], local[:, 1]
        window = (x > -0.5) & (x < 4.5)
        sides = {}
        for name, mask in (("left", window & (y > 0.3) & (y < 9)), ("right", window & (y < -0.3) & (y > -9))):
            sides[name] = float(np.percentile(np.abs(y[mask]), 20)) if mask.sum() >= 5 else None
        ahead = (x > vehicle.front) & (np.abs(y) < vehicle.half_width + 0.5)
        front = float(x[ahead].min()) if ahead.any() else math.inf
        near = (x > front - 0.2) & (x < front + 1.0) & (np.abs(y) < vehicle.half_width + 0.5)
        span = float(np.ptp(y[near])) if near.sum() > 2 else 0.0
        left, right = sides["left"], sides["right"]
        nominal = cfg["side_distance_m"]
        if left is not None and right is not None:
            target = (left - right)/2
        elif right is not None:
            target = nominal - right
        elif left is not None:
            target = left - nominal
        else:
            target = 0.0
        target = float(np.clip(target, -2.0, 2.0))

        if self.mode == "follow" and front < cfg["turn_radius_m"] + nominal and span > 1.8:
            self.mode = "turn"
            self.turn_goal = wrap(heading + cfg["turn_side"]*math.pi/2)
        if self.mode == "turn":
            if abs(wrap(self.turn_goal - yaw)) < 0.12:
                self.mode = "follow"
            else:
                return cfg["turn_speed_m_s"], cfg["turn_side"]/cfg["turn_radius_m"]

        lookahead = cfg["lookahead_m"]
        c, s = math.cos(relative), math.sin(relative)
        ly = s*lookahead + c*target
        curvature = 2*ly/(lookahead**2 + target**2)
        slow = np.interp(front, [cfg["turn_radius_m"] + nominal, 15.0],
                         [cfg["turn_speed_m_s"], cfg["cruise_speed_m_s"]])
        return float(slow), float(np.clip(curvature, -1/vehicle.min_radius, 1/vehicle.min_radius))


class PathTracker:
    def __init__(self, legs, vehicle, cfg):
        self.legs = [(d, np.asarray(p, dtype=float)) for d, p in legs if len(p) >= 2]
        self.vehicle, self.cfg = vehicle, cfg
        self.leg, self.index, self.waiting, self.remaining = 0, 0, False, math.inf

    @property
    def on_last_leg(self):
        return self.leg == len(self.legs) - 1

    def update(self, pose, speed):
        if self.leg >= len(self.legs):
            return 0.0, 0.0, "done"
        direction, points = self.legs[self.leg]
        window = points[self.index:self.index + 40, :2]
        distances = np.hypot(window[:, 0] - pose[0], window[:, 1] - pose[1])
        self.index += int(np.argmin(distances))
        error = float(distances.min())
        end = points[-1]
        past_end = direction*to_local(end, [pose[:2]])[0][0] > -0.03
        if self.waiting or past_end or self.index >= len(points) - 1:
            self.waiting = True
            if abs(speed) > 0.05:
                return 0.0, 0.0, "stop"
            self.leg, self.index, self.waiting = self.leg + 1, 0, False
            return 0.0, 0.0, "done" if self.leg >= len(self.legs) else "stop"
        if error > self.cfg["max_tracking_error_m"]:
            return 0.0, 0.0, "deviated"
        lookahead = self.cfg["lookahead_forward_m" if direction > 0 else "lookahead_reverse_m"]
        steps = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(points[self.index:, :2], axis=0).T))))
        remaining = self.remaining = float(steps[-1])
        if remaining > lookahead:
            target = points[self.index + int(np.searchsorted(steps, lookahead))][:2]
        else:
            extra = direction*(lookahead - remaining)
            target = end[:2] + extra*np.array([math.cos(end[2]), math.sin(end[2])])
        lx, ly = to_local(pose, [target])[0]
        curvature = 2*ly/(lx*lx + ly*ly)
        limit = self.cfg["speed_forward_m_s" if direction > 0 else "speed_reverse_m_s"]
        v = max(self.cfg["min_speed_m_s"], min(limit, math.sqrt(2*self.cfg["decel_m_s2"]*remaining)))
        return direction*v, float(np.clip(curvature, -1/self.vehicle.min_radius,
                                          1/self.vehicle.min_radius)), "track"


def path_blocked(points, speed, curvature, vehicle, reach, side_margin):
    if abs(speed) < 1e-3 or not len(points):
        return math.inf
    direction = math.copysign(1.0, speed)
    nearby = points[np.hypot(points[:, 0], points[:, 1]) < reach + vehicle.front + side_margin + 2]
    if not len(nearby):
        return math.inf
    for s in np.arange(0.0, reach + 0.1, 0.1):
        if abs(curvature) > 1e-4:
            yaw = direction*s*curvature
            pose = (math.sin(yaw)/curvature, (1 - math.cos(yaw))/curvature, yaw)
        else:
            pose = (direction*s, 0.0, 0.0)
        if vehicle.contains(pose, nearby, side_margin).any():
            return s
    return math.inf


def moving_clusters(points, min_points, radius=0.5):
    if len(points) < min_points:
        return points[:0]
    d = np.hypot(*(points[:, None, :] - points[None, :, :]).transpose(2, 0, 1))
    return points[(d < radius).sum(axis=1) >= min_points]
