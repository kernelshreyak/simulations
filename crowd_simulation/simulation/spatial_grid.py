"""Sorted uniform grid.  Cell ids are sorted on GPU; each query visits 3x3 cells.

Unlike a dense N-by-N distance matrix this requires O(N) storage.  The bounded
per-cell loop is intentional: crowded cells are capped for predictable frame time.
"""
import numpy as np

class SpatialGrid:
    def __init__(self, xp, half_extent, cell_size):
        self.xp, self.half_extent, self.cell_size = xp, half_extent, cell_size
        self.width = int(np.ceil(2 * half_extent / cell_size))
        self.cells = self.width * self.width
        self.order = self.ids = self.starts = self.ends = None

    def build(self, x, y, active):
        xp = self.xp
        cx = xp.clip(((x + self.half_extent) / self.cell_size).astype(xp.int32), 0, self.width - 1)
        cy = xp.clip(((y + self.half_extent) / self.cell_size).astype(xp.int32), 0, self.width - 1)
        # Inactive agents get an out-of-range id and are excluded by the search kernel.
        ids = cx + cy * self.width
        ids = xp.where(active, ids, self.cells).astype(xp.int32)
        self.order = xp.argsort(ids).astype(xp.int32)
        self.ids = ids[self.order]
        self.starts = xp.searchsorted(self.ids, xp.arange(self.cells, dtype=xp.int32), side='left').astype(xp.int32)
        self.ends = xp.searchsorted(self.ids, xp.arange(self.cells, dtype=xp.int32), side='right').astype(xp.int32)
        return cx, cy

def cpu_grid_neighbor_pairs(x, y, interaction_radius, half_extent, cell_size):
    """Reference implementation used only by tests, not by the simulation loop."""
    width=int(np.ceil(2*half_extent/cell_size)); buckets={}
    for i,(px,py) in enumerate(zip(x,y)):
        c=(min(width-1,max(0,int((px+half_extent)/cell_size))),min(width-1,max(0,int((py+half_extent)/cell_size))))
        buckets.setdefault(c,[]).append(i)
    pairs=set()
    for (cx,cy), items in buckets.items():
        for i in items:
            for yy in range(cy-1,cy+2):
                for xx in range(cx-1,cx+2):
                    for j in buckets.get((xx,yy),[]):
                        if j>i and (x[i]-x[j])**2+(y[i]-y[j])**2 <= interaction_radius**2: pairs.add((i,j))
    return pairs
