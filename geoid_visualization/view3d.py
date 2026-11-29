"""Interactive 3D geoid globe (PyVista / VTK).

The surface is displaced radially by the geoid height, heavily exaggerated:
the real +/-100 m bumps are invisible on a 6371 km radius. The reference
ellipsoid is drawn as a unit sphere, so only the geoid's departure from it
is shown.

Drag: rotate | scroll: zoom | shift+drag: pan
p or right-click: probe | space: spin | c: coastlines | e: reference sphere | v: reset
"""
import cartopy.io.shapereader as shpreader
import numpy as np
import pyvista as pv

from geoid import CMAP, VMAX, Geoid

EARTH_RADIUS_M = 6_371_000.0
START_EXAGGERATION = 3000.0
SCALARS = "Geoid height (m)"


def unit_vectors(lon, lat):
    lon, lat = np.radians(lon), np.radians(lat)
    return np.column_stack([np.cos(lat) * np.cos(lon),
                            np.cos(lat) * np.sin(lon),
                            np.sin(lat)])


def coastline_points(resolution="110m", max_step=1.0):
    """Natural Earth coastlines as (lon/lat array, VTK line connectivity)."""
    path = shpreader.natural_earth(resolution, "physical", "coastline")
    points, cells, offset = [], [], 0
    for geometry in shpreader.Reader(path).geometries():
        for line in getattr(geometry, "geoms", [geometry]):
            # Add vertices so segments follow the relief instead of cutting it.
            coords = np.asarray(line.segmentize(max_step).coords)[:, :2]
            points.append(coords)
            cells.append(np.r_[len(coords), np.arange(offset, offset + len(coords))])
            offset += len(coords)
    return np.vstack(points), np.hstack(cells)


class Globe3D:
    def __init__(self, geoid: Geoid, off_screen: bool = False):
        self.geoid = geoid
        self.exaggeration = START_EXAGGERATION
        self.spinning = False

        # 0.5 degree mesh, including both +/-180 so the seam is closed.
        lon, lat = np.meshgrid(np.linspace(-180, 180, 721), np.linspace(-90, 90, 361))
        self.heights = geoid.sample(lon, lat).ravel()
        self.directions = unit_vectors(lon.ravel(), lat.ravel())
        self.surface = pv.StructuredGrid()
        self.surface.points = self.displaced(self.directions, self.heights)
        self.surface.dimensions = (lon.shape[1], lon.shape[0], 1)
        self.surface[SCALARS] = self.heights

        lonlat, cells = coastline_points()
        self.coast_heights = geoid.sample(lonlat[:, 0], lonlat[:, 1])
        self.coast_directions = unit_vectors(lonlat[:, 0], lonlat[:, 1])
        self.coast = pv.PolyData(self.coast_points(), lines=cells)

        self.plotter = pl = pv.Plotter(off_screen=off_screen, window_size=(1200, 900),
                                       title="EGM96 geoid - 3D")
        pl.set_background("#0d1117", top="#1f2733")
        self.surface_actor = pl.add_mesh(
            self.surface, scalars=SCALARS, cmap=CMAP, clim=(-VMAX, VMAX),
            smooth_shading=True, ambient=0.25, diffuse=0.8, specular=0.15,
            scalar_bar_args=dict(title=SCALARS, color="white", vertical=False,
                                 position_x=0.25, position_y=0.04, width=0.5,
                                 n_labels=5, fmt="%.0f"))
        self.coast_actor = pl.add_mesh(self.coast, color="black", line_width=1.5,
                                       pickable=False)
        self.reference_actor = pl.add_mesh(
            pv.Sphere(radius=1.0, theta_resolution=36, phi_resolution=19),
            style="wireframe", color="white", opacity=0.2, pickable=False)
        self.reference_actor.SetVisibility(False)

        pl.add_text("Drag: rotate   Scroll: zoom   P / right-click: probe\n"
                    "Space: spin   C: coastlines   E: reference sphere   V: reset view",
                    position="upper_left", font_size=9, color="white")
        self.set_camera()

    def displaced(self, directions, heights, lift=0.0):
        radius = 1.0 + lift + heights * self.exaggeration / EARTH_RADIUS_M
        return directions * radius[:, None]

    def coast_points(self):
        return self.displaced(self.coast_directions, self.coast_heights, lift=0.002)

    def set_exaggeration(self, value: float):
        self.exaggeration = value
        self.surface.points = self.displaced(self.directions, self.heights)
        self.coast.points = self.coast_points()

    def set_camera(self):
        """Look at the Indian Ocean geoid low with north up."""
        self.plotter.camera_position = [tuple(4.9 * unit_vectors(78.0, 10.0)[0]),
                                        (0, 0, 0), (0, 0, 1)]

    def probe(self, point):
        if point is None:
            return
        x, y, z = point
        lon = np.degrees(np.arctan2(y, x))
        lat = np.degrees(np.arcsin(z / np.linalg.norm(point)))
        self.plotter.add_text(self.geoid.describe(lon, lat), name="probe",
                              position="upper_right", font_size=11, color="white")

    def toggle(self, actor):
        actor.SetVisibility(not actor.GetVisibility())
        self.plotter.render()

    def toggle_spin(self):
        self.spinning = not self.spinning

    def spin_step(self, _step):
        if self.spinning:
            self.plotter.camera.Azimuth(0.4)
            self.plotter.render()

    def show(self):
        pl = self.plotter
        pl.add_slider_widget(self.set_exaggeration, [0, 10000], value=self.exaggeration,
                             title="Vertical exaggeration", pointa=(0.70, 0.86),
                             pointb=(0.96, 0.86), color="white", fmt="%.0f x",
                             interaction_event="always", title_height=0.018,
                             slider_width=0.025, tube_width=0.004)
        pl.enable_surface_point_picking(callback=self.probe, show_message=False,
                                        show_point=True, color="yellow", point_size=12)
        pl.add_key_event("space", self.toggle_spin)
        pl.add_key_event("c", lambda: self.toggle(self.coast_actor))
        pl.add_key_event("e", lambda: self.toggle(self.reference_actor))
        pl.add_key_event("v", self.set_camera)
        pl.add_timer_event(max_steps=10**9, duration=30, callback=self.spin_step)
        pl.show()


def main():
    Globe3D(Geoid()).show()


if __name__ == "__main__":
    main()
