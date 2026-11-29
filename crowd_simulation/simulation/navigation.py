"""Shared waypoint navigation; no per-agent path searches occur at runtime."""
import numpy as np

def steer_around_obstacles(x, y, gx, gy, obstacles, clearance=1.8):
    """CPU initialization helper: route agents which begin behind a circular obstacle.
    Dynamic local forces still provide collision avoidance."""
    for ox, oy, radius in obstacles:
        # A simple side waypoint prevents direct-through-obstacle goals in demo layouts.
        near = (x-ox)**2 + (y-oy)**2 < (radius + clearance)**2
        side = np.where(y < oy, -1.0, 1.0)
        gx[near] = ox
        gy[near] = oy + side[near] * (radius + clearance)
    return gx, gy
