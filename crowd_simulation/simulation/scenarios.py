import numpy as np

def make_scenario(name, n, cfg, seed=7):
    rng = np.random.default_rng(seed)
    h = cfg.room_half_extent
    radius = np.clip(rng.normal(cfg.agent_radius_mean, cfg.agent_radius_variance, n), .16, .45).astype('f4')
    speed = np.clip(rng.normal(cfg.desired_speed_mean, cfg.desired_speed_variance, n), .65, 2.0).astype('f4')
    group = np.zeros(n, np.int32)
    obstacles = []
    if name == 'counterflow':
        x = rng.uniform(-h + 2, h - 2, n).astype('f4')
        y = rng.uniform(-7.0, 7.0, n).astype('f4')
        group[n//2:] = 1
        gx = np.where(group == 0, h - 2, -h + 2).astype('f4'); gy = y.copy()
        # corridor walls at y +/- 8 are handled by rectangular room + virtual walls in kernel
        obstacles = [(0., -8.0, .1), (0., 8.0, .1)]
    else:
        # exits centered on east wall; inner pillars create useful circulation.
        x = rng.uniform(-h + 2, h - 4, n).astype('f4'); y = rng.uniform(-h + 2, h - 2, n).astype('f4')
        gx = np.full(n, h + 1.0, 'f4'); gy = rng.uniform(-3., 3., n).astype('f4')
        obstacles = [(-5., -6., 2.0), (-4., 7., 2.2), (7., 0., 1.8)]
        # rejection avoids initialized pillar overlap
        for ox, oy, r in obstacles:
            bad = (x-ox)**2+(y-oy)**2 < (r+radius+.05)**2
            x[bad] = ox - r - radius[bad] - .15
    return dict(x=x, y=y, gx=gx, gy=gy, radius=radius, speed=speed, group=group,
                obstacles=np.asarray(obstacles, dtype='f4'))
