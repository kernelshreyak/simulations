# Geoid Visualization (EGM96)

Interactive 2D and 3D views of the Earth's geoid: how far mean sea level sits
above or below the WGS84 reference ellipsoid (about -107 m to +85 m).

New to the idea? Read [EXPLAINER.md](EXPLAINER.md): why it bulges and why values go negative.

## Run

```bash
uv venv .venv
uv pip install --python .venv/bin/python -r requirements.txt
.venv/bin/python main.py        # both windows
.venv/bin/python main.py 2d     # map only
.venv/bin/python main.py 3d     # globe only
```

## Controls

| 2D map (Matplotlib + Cartopy) | 3D globe (PyVista / VTK) |
| --- | --- |
| Drag: rotate globe, or pan flat maps | Drag: rotate, shift+drag: pan |
| Scroll: zoom | Scroll: zoom |
| Hover: read geoid height | `p` or right-click: read geoid height |
| Side panel: projection and layers | Slider: vertical exaggeration |
| `r`: reset view | `space` spin, `c` coastlines, `e` reference sphere, `v` reset view |

## Data

NGA EGM96 15-arcminute grid, as distributed with PROJ. A system copy in
`/usr/share/proj` is used if present; otherwise it is downloaded from
`cdn.proj.org` into `data/`. Coastlines are Natural Earth, downloaded by Cartopy
on first use.

The 3D relief is exaggerated (3000x by default) and the reference ellipsoid is
drawn as a sphere, so the bumps show geoid height only, not Earth's flattening
or topography.
