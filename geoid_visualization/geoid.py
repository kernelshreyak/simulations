"""EGM96 geoid data: loading, sampling and the shared colour scale.

Geoid height N (metres) is the height of the mean-sea-level equipotential
surface above (+) or below (-) the WGS84 reference ellipsoid.
"""
from pathlib import Path
from urllib.request import urlretrieve

import numpy as np
import rasterio
from matplotlib.colors import LinearSegmentedColormap

DATA_DIR = Path(__file__).parent / "data"
CDN_URL = "https://cdn.proj.org/us_nga_egm96_15.tif"
LOCAL_GRIDS = [
    Path("/usr/share/proj/us_nga_egm96_15.tif"),
    Path("/usr/share/proj/egm96_15.gtx"),
    DATA_DIR / "us_nga_egm96_15.tif",
]

# Diverging scale: blue (below ellipsoid) - neutral gray (zero) - red (above).
CMAP = LinearSegmentedColormap.from_list(
    "geoid",
    ["#08306b", "#2a78d6", "#9cc3ee", "#f0efec", "#f2a9a0", "#e34948", "#7a0f17"],
)
VMAX = 110.0  # symmetric colour limits, metres


def find_grid() -> Path:
    """Return a local EGM96 grid, downloading it from the PROJ CDN if needed."""
    for path in LOCAL_GRIDS:
        if path.exists():
            return path
    DATA_DIR.mkdir(exist_ok=True)
    target = DATA_DIR / "us_nga_egm96_15.tif"
    partial = target.with_suffix(".part")
    print(f"Downloading {CDN_URL} ...")
    urlretrieve(CDN_URL, partial)
    partial.rename(target)
    return target


class Geoid:
    """Global grid with rows ordered north to south and columns west to east."""

    def __init__(self, path: Path | None = None):
        self.path = path or find_grid()
        with rasterio.open(self.path) as src:
            self.values = src.read(1).astype(np.float32)
            transform = src.transform
            rows, cols = src.shape
        # Coordinates of the cell centres (the grid nodes).
        self.lons = transform.c + transform.a * (np.arange(cols) + 0.5)
        self.lats = transform.f + transform.e * (np.arange(rows) + 0.5)
        self.dlon, self.dlat = transform.a, transform.e

    def sample(self, lon, lat):
        """Bilinearly interpolated geoid height; accepts scalars or arrays."""
        rows, cols = self.values.shape
        x = np.mod(np.asarray(lon, dtype=float) - self.lons[0], 360.0) / self.dlon
        y = np.clip((np.asarray(lat, dtype=float) - self.lats[0]) / self.dlat, 0, rows - 1)
        x0 = np.floor(x).astype(int)
        y0 = np.minimum(np.floor(y).astype(int), rows - 2)
        fx, fy = x - x0, y - y0
        x0, x1 = x0 % cols, (x0 + 1) % cols
        v = self.values
        top = v[y0, x0] * (1 - fx) + v[y0, x1] * fx
        bottom = v[y0 + 1, x0] * (1 - fx) + v[y0 + 1, x1] * fx
        return top * (1 - fy) + bottom * fy

    def describe(self, lon: float, lat: float) -> str:
        ns = "N" if lat >= 0 else "S"
        ew = "E" if lon >= 0 else "W"
        return (f"{abs(lat):6.2f}°{ns}  {abs(lon):7.2f}°{ew}   "
                f"N = {float(self.sample(lon, lat)):+.2f} m")
