from __future__ import division

import math
from collections import namedtuple

import numpy as np


CoarseEstimate = namedtuple(
    'CoarseEstimate', 'x y z yaw length_coverage width_coverage top_points')


def estimate_coarse_box(points, length, width, height,
                        top_surface_tolerance=0.015, min_points=250,
                        min_top_points=50, min_pca_ratio=1.10,
                        min_length_coverage=0.45,
                        min_width_coverage=0.35,
                        max_dimension_ratio=1.80):
    """Coarse horizontal OBB for navigation; not a manipulation estimate."""
    cloud = np.asarray(points, dtype=np.float64)
    if cloud.ndim != 2 or cloud.shape[1] != 3:
        raise ValueError('points must have shape Nx3')
    cloud = cloud[np.all(np.isfinite(cloud), axis=1)]
    if cloud.shape[0] < int(min_points):
        raise ValueError('not enough points')
    top_level = np.percentile(cloud[:, 2], 95.0)
    top = cloud[cloud[:, 2] >= top_level - float(top_surface_tolerance)]
    if top.shape[0] < int(min_top_points):
        raise ValueError('not enough top points')
    mean = np.mean(top[:, :2], axis=0)
    centered = top[:, :2] - mean
    covariance = np.dot(centered.T, centered) / top.shape[0]
    values, vectors = np.linalg.eigh(covariance)
    if values[0] <= 1e-10 or values[1] / values[0] < float(min_pca_ratio):
        raise ValueError('degenerate PCA')
    major = vectors[:, 1]
    minor = np.array((-major[1], major[0]))
    major_projection = np.dot(centered, major)
    minor_projection = np.dot(centered, minor)
    major_span = np.ptp(major_projection)
    minor_span = np.ptp(minor_projection)
    length_coverage = major_span / float(length)
    width_coverage = minor_span / float(width)
    if (length_coverage < float(min_length_coverage) or
            width_coverage < float(min_width_coverage) or
            length_coverage > float(max_dimension_ratio) or
            width_coverage > float(max_dimension_ratio)):
        raise ValueError('inadequate dimension coverage')
    center = (mean + 0.5 * (major_projection.min() +
                           major_projection.max()) * major +
              0.5 * (minor_projection.min() +
                     minor_projection.max()) * minor)
    yaw = (math.atan2(major[1], major[0]) + math.pi / 2.0) % math.pi \
        - math.pi / 2.0
    z = float(np.median(top[:, 2])) - float(height) / 2.0
    return CoarseEstimate(float(center[0]), float(center[1]), z, yaw,
                          length_coverage, width_coverage, top.shape[0])
