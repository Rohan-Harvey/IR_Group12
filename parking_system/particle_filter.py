import math

import numpy as np
from scipy.ndimage import distance_transform_edt

from .geometry import wrap


def odometry_delta(previous, current):
    dx, dy = np.asarray(current[:2])-np.asarray(previous[:2])
    c, s = math.cos(previous[2]), math.sin(previous[2])
    return np.array([c*dx+s*dy, -s*dx+c*dy, wrap(current[2]-previous[2])])


def systematic_resample(weights, rng):
    weights = np.asarray(weights, dtype=float)
    cumulative = np.cumsum(weights/weights.sum())
    cumulative[-1] = 1.0
    positions = (rng.random()+np.arange(len(weights)))/len(weights)
    return np.searchsorted(cumulative, positions, side="right")


def weighted_pose(particles, weights):
    particles, weights = np.asarray(particles), np.asarray(weights)
    mean = np.array([weights @ particles[:, 0], weights @ particles[:, 1],
                     math.atan2(weights @ np.sin(particles[:, 2]),
                                weights @ np.cos(particles[:, 2]))])
    errors = particles-mean
    errors[:, 2] = wrap(errors[:, 2])
    covariance = (errors*weights[:, None]).T @ errors
    return mean, covariance


class LikelihoodMap:
    def __init__(self, occupancy, resolution, origin, config):
        data = np.asarray(occupancy)
        self.origin = np.asarray(origin, dtype=float)
        self.resolution = float(resolution)
        self.height, self.width = data.shape
        occupied = data >= config["occupied_threshold"]
        if not occupied.any():
            raise ValueError("map has no obstacles yet")
        self.occupied = occupied
        self.known = data >= 0
        self.maximum_distance = config["max_obstacle_distance_m"]
        self.distance = np.minimum(distance_transform_edt(~occupied)*resolution,
                                   self.maximum_distance)

    def indices(self, points):
        points = np.asarray(points)
        local = points-self.origin[:2]
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        x = np.floor((c*local[..., 0]+s*local[..., 1])/self.resolution).astype(int)
        y = np.floor((-s*local[..., 0]+c*local[..., 1])/self.resolution).astype(int)
        inside = (x >= 0) & (x < self.width) & (y >= 0) & (y < self.height)
        return x, y, inside

    def pose_allowed_at(self, points):
        x, y, inside = self.indices(points)
        out = np.zeros(inside.shape, dtype=bool)
        out[inside] = ~self.occupied[y[inside], x[inside]]
        return out

    def obstacle_distances(self, points):
        x, y, inside = self.indices(points)
        out = np.full(inside.shape, self.maximum_distance)
        out[inside] = np.where(self.known[y[inside], x[inside]],
                               self.distance[y[inside], x[inside]], self.maximum_distance)
        return out


class ParticleFilter:
    def __init__(self, likelihood_map, config):
        self.map = likelihood_map
        self.config = dict(config)
        self.count = int(config["particle_count"])
        self.rng = np.random.default_rng(config["random_seed"])
        self.particles = None
        self.weights = np.full(self.count, 1.0/self.count)

    def initialize(self, initial_pose):
        initial_pose = np.asarray(initial_pose, dtype=float)
        deviations = [self.config["initial_position_std_m"]]*2
        deviations += [math.radians(self.config["initial_heading_std_deg"])]
        parts = []
        remaining = self.count
        for _ in range(12):
            proposals = initial_pose+self.rng.normal(size=(remaining*2, 3))*deviations
            proposals[:, 2] = wrap(proposals[:, 2])
            proposals = proposals[self.map.pose_allowed_at(proposals[:, :2])][:remaining]
            parts.append(proposals)
            remaining -= len(proposals)
            if not remaining:
                break
        if remaining:
            raise ValueError("initial pose not in free map space")
        self.particles = np.concatenate(parts)
        self.weights.fill(1.0/self.count)

    def predict(self, delta):
        delta = np.asarray(delta, dtype=float)
        distance = float(np.linalg.norm(delta[:2]))
        turn = abs(delta[2])
        translation_std = (self.config["translation_std_per_sqrt_m"]*math.sqrt(distance)
                           + self.config["translation_std_per_rad"]*turn)
        rotation_std = (self.config["rotation_std_rad_per_sqrt_m"]*math.sqrt(distance)
                        + self.config["rotation_std_rad_per_rad"]*turn)
        noise = self.rng.normal(size=(self.count, 3))*[translation_std, translation_std, rotation_std]
        motion = delta+noise
        c, s = np.cos(self.particles[:, 2]), np.sin(self.particles[:, 2])
        self.particles[:, 0] += c*motion[:, 0]-s*motion[:, 1]
        self.particles[:, 1] += s*motion[:, 0]+c*motion[:, 1]
        self.particles[:, 2] = wrap(self.particles[:, 2]+motion[:, 2])

    def correct(self, angles, ranges, minimum_range, maximum_range, laser_pose):
        angles, ranges = np.asarray(angles, dtype=float), np.asarray(ranges, dtype=float)
        maximum = min(maximum_range, self.config["laser_max_range_m"])
        valid = np.flatnonzero(np.isfinite(ranges) & (ranges >= minimum_range) & (ranges < maximum-0.02))
        if len(valid) < self.config["min_beams"]:
            raise ValueError("too few laser returns")
        ids = valid[np.linspace(0, len(valid)-1, min(len(valid), self.config["max_beams"]), dtype=int)]
        angles, ranges = angles[ids]+laser_pose[2], ranges[ids]
        local = np.column_stack((ranges*np.cos(angles), ranges*np.sin(angles)))+laser_pose[:2]
        c, s = np.cos(self.particles[:, 2]), np.sin(self.particles[:, 2])
        ends = np.empty((self.count, len(ids), 2))
        ends[..., 0] = self.particles[:, 0, None]+c[:, None]*local[:, 0]-s[:, None]*local[:, 1]
        ends[..., 1] = self.particles[:, 1, None]+s[:, None]*local[:, 0]+c[:, None]*local[:, 1]
        distances = self.map.obstacle_distances(ends)
        sigma = self.config["laser_sigma_m"]
        random = self.config["random_measurement_probability"]
        likelihood = (1-random)*np.exp(-0.5*(distances/sigma)**2)+random
        log_weights = np.log(np.maximum(self.weights, np.finfo(float).tiny))+np.log(likelihood).sum(axis=1)
        log_weights[~self.map.pose_allowed_at(self.particles[:, :2])] = -np.inf
        peak = np.max(log_weights)
        if not math.isfinite(peak):
            raise ValueError("lost")
        weights = np.exp(log_weights-peak)
        self.weights = weights/weights.sum()
        mean, covariance = weighted_pose(self.particles, self.weights)
        if 1.0/np.sum(self.weights**2) < self.count*self.config["resample_ess_fraction"]:
            self.particles = self.particles[systematic_resample(self.weights, self.rng)].copy()
            self.weights.fill(1.0/self.count)
        return mean, covariance
