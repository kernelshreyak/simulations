"""Interactive 2D geoid map (Matplotlib + Cartopy).

Globe projection: drag to rotate, scroll to zoom.
Flat projections: drag to pan, scroll to zoom.
Hover anywhere to read the geoid height.
"""
import cartopy.crs as ccrs
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.widgets import CheckButtons, RadioButtons

from geoid import CMAP, VMAX, Geoid

PROJECTIONS = {
    "Globe": None,
    "Robinson": ccrs.Robinson,
    "Mollweide": ccrs.Mollweide,
    "Plate Carrée": ccrs.PlateCarree,
}
MAP_RECT = [0.17, 0.12, 0.81, 0.78]


class Map2D:
    def __init__(self, geoid: Geoid):
        self.geoid = geoid
        self.name = "Globe"
        self.center = [78.0, 10.0]  # lon, lat: starts over the Indian Ocean low
        self.show = {"Contours": True, "Coastlines": True, "Graticule": True}
        self.drag = None
        self.frame_pending = False
        self.ax = None

        self.fig = plt.figure(figsize=(13, 8))
        self.fig.canvas.manager.set_window_title("EGM96 geoid - 2D")
        self.cax = self.fig.add_axes([0.30, 0.07, 0.55, 0.022])
        self.readout = self.fig.text(0.575, 0.965, "Hover over the map",
                                     ha="center", family="monospace", fontsize=12)

        self.radio = RadioButtons(self.fig.add_axes([0.012, 0.66, 0.14, 0.22], title="Projection"),
                                  list(PROJECTIONS))
        self.radio.on_clicked(self.set_projection)
        self.checks = CheckButtons(self.fig.add_axes([0.012, 0.45, 0.14, 0.17], title="Layers"),
                                   list(self.show), list(self.show.values()))
        self.checks.on_clicked(self.toggle)
        self.fig.text(0.012, 0.40, "Drag: rotate / pan\nScroll: zoom\nr: reset view",
                      va="top", fontsize=9, color="#555555")

        for event, handler in [("button_press_event", self.on_press),
                               ("button_release_event", self.on_release),
                               ("motion_notify_event", self.on_motion),
                               ("scroll_event", self.on_scroll),
                               ("key_press_event", self.on_key),
                               ("draw_event", self.on_drawn)]:
            self.fig.canvas.mpl_connect(event, handler)

        self.zoom = 1.0
        mesh = self.draw()
        bar = self.fig.colorbar(mesh, cax=self.cax, orientation="horizontal")
        bar.set_label("Geoid height above WGS84 ellipsoid (m)")

    @property
    def is_globe(self) -> bool:
        return self.name == "Globe"

    def projection(self):
        if self.is_globe:
            return ccrs.Orthographic(*self.center)
        return PROJECTIONS[self.name]()

    def draw(self, preview: bool = False):
        """Rebuild the map axes. `preview` is the fast version used while dragging."""
        if self.ax is not None:
            self.ax.remove()
        self.ax = self.fig.add_axes(MAP_RECT, projection=self.projection())
        self.ax.set_global()
        if self.is_globe:
            self.apply_globe_zoom()

        step = 8 if preview else 2  # 2 deg while dragging, 0.5 deg otherwise
        g = self.geoid
        lons = np.append(g.lons[::step], g.lons[0] + 360.0)  # close the seam
        lats = g.lats[::step]
        values = g.values[::step, ::step]
        values = np.column_stack([values, values[:, 0]])
        plate = ccrs.PlateCarree()

        mesh = self.ax.pcolormesh(lons, lats, values, cmap=CMAP, vmin=-VMAX, vmax=VMAX,
                                  shading="nearest", transform=plate, rasterized=True)
        if self.show["Contours"] and not preview:
            lines = self.ax.contour(lons, lats, values, levels=np.arange(-100, 101, 10),
                                    colors="#333333", linewidths=0.5, transform=plate)
            self.ax.clabel(lines, lines.levels[::2], fmt="%d", fontsize=7)
        if self.show["Coastlines"]:
            self.ax.coastlines("110m" if preview else "50m", linewidth=0.7, color="black")
        if self.show["Graticule"] and not preview:
            self.ax.gridlines(color="#666666", linewidth=0.4, alpha=0.6)
        self.ax.set_title("EGM96 geoid undulation", pad=8)
        self.fig.canvas.draw_idle()
        return mesh

    def apply_globe_zoom(self):
        radius = 6378137.0 / self.zoom
        self.ax.set_xlim(-radius, radius)
        self.ax.set_ylim(-radius, radius)

    # --- events ---------------------------------------------------------
    def set_projection(self, name: str):
        self.name, self.zoom = name, 1.0
        self.draw()

    def toggle(self, label: str):
        self.show[label] = not self.show[label]
        self.draw()

    def on_press(self, event):
        if event.inaxes is not self.ax or event.button != 1:
            return
        if self.is_globe:
            self.drag = (event.x, event.y, *self.center)
        else:
            self.drag = (event.x, event.y, *self.ax.get_xlim(), *self.ax.get_ylim())

    def on_motion(self, event):
        if self.drag is not None:
            if self.is_globe:
                if self.frame_pending:  # skip events until the last frame is shown
                    return
                self.frame_pending = True
                x, y, lon, lat = self.drag
                speed = 0.3 / self.zoom  # degrees per pixel
                self.center = [(lon - (event.x - x) * speed + 180) % 360 - 180,
                               float(np.clip(lat - (event.y - y) * speed, -90, 90))]
                self.draw(preview=True)
            else:
                x, y, x0, x1, y0, y1 = self.drag
                box = self.ax.get_window_extent()
                dx = (event.x - x) * (x1 - x0) / box.width
                dy = (event.y - y) * (y1 - y0) / box.height
                self.ax.set_xlim(x0 - dx, x1 - dx)
                self.ax.set_ylim(y0 - dy, y1 - dy)
                self.fig.canvas.draw_idle()
            return

        text = "Hover over the map"
        if event.inaxes is self.ax and event.xdata is not None:
            lon, lat = ccrs.PlateCarree().transform_point(
                event.xdata, event.ydata, self.ax.projection)
            if np.isfinite(lon) and np.isfinite(lat):
                text = self.geoid.describe(lon, lat)
        if text != self.readout.get_text():
            self.readout.set_text(text)
            self.fig.canvas.draw_idle()

    def on_drawn(self, _event):
        self.frame_pending = False

    def on_release(self, event):
        if self.drag is None:
            return
        moved = (event.x, event.y) != self.drag[:2]
        if self.is_globe and moved:
            self.frame_pending = False
            self.on_motion(event)  # apply the final mouse position
        self.drag = None
        if self.is_globe and moved:
            self.draw()  # restore full detail

    def on_scroll(self, event):
        if event.inaxes is not self.ax:
            return
        factor = 1.25 if event.button == "up" else 0.8
        if self.is_globe:
            self.zoom = float(np.clip(self.zoom * factor, 1.0, 12.0))
            self.apply_globe_zoom()
        else:
            for get, set_, c in [(self.ax.get_xlim, self.ax.set_xlim, event.xdata),
                                 (self.ax.get_ylim, self.ax.set_ylim, event.ydata)]:
                lo, hi = get()
                set_(c + (lo - c) / factor, c + (hi - c) / factor)
        self.fig.canvas.draw_idle()

    def on_key(self, event):
        if event.key == "r":
            self.center, self.zoom = [78.0, 10.0], 1.0
            self.draw()


def main():
    plt.rcParams["toolbar"] = "toolbar2"
    plt.rcParams["keymap.home"] = ["h", "home"]  # free "r" for our reset
    view = Map2D(Geoid())
    plt.show()
    return view


if __name__ == "__main__":
    main()
