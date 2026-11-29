# Why does the geoid bulge in and out?

## Negative only means "below the reference"

Geoid height `N` is the gap between two surfaces:

- **Reference ellipsoid (WGS84):** a smooth, slightly squashed ball. It is a
  mathematical best fit to the Earth, not something physical.
- **Geoid:** the shape a motionless global ocean would take, extended under the
  continents. It follows the real pull of gravity (including Earth's spin).

```
           geoid above:  N > 0
              .-~~~-.
 ------------/-------\-----------------------  ellipsoid:  N = 0
                       \_______/
                          geoid below:  N < 0
```

`N = -106 m` south of India means sea level there is 106 m **closer to the
Earth's centre than the ellipsoid predicts**. Nothing is negative about the
gravity or the water itself. It is like an elevation measured from an average.

## Why the surface is uneven

The Earth's mass is not evenly spread. Water settles until its surface is
"level", meaning every point on it has the same gravity potential.

- **Extra mass** in a region pulls water towards it, so sea level piles up: **high**.
- **Missing mass** pulls less, water drifts to stronger neighbours: **low**.

So a level surface is not a perfectly smooth one.

## "Why doesn't water flow into the low spots?"

Because they are not holes. The geoid *is* level: "downhill" is defined by gravity,
not by distance from the ellipsoid. A ship sailing from New Guinea (+84 m) to
south of India (-106 m) gets about 190 m closer to the reference surface without
ever going downhill.

## Where the mass differences are

| Size of feature | Main source |
| --- | --- |
| Thousands of km (broad highs and lows) | Density differences deep in the mantle |
| Hundreds of km (local ripples) | Mountains, trenches, crust and upper mantle |

- The big patches **do not follow the continents**, because their sources lie far
  below them.
- Deep down it is not as simple as "heavy = high". The mantle slowly flows, and
  that flow also dents the surface and internal boundaries. The geoid is the net
  effect, which can even have the opposite sign.
- Mountains matter less than you might expect: light crustal "roots" underneath
  offset much of their extra mass (isostasy).
- **Indian Ocean low:** the deepest one. Its cause is still debated; explanations
  involve unusually light or heavy material at various depths in the mantle.
- **Hudson Bay low:** partly because the land is still rebounding after the
  ice-age ice sheet melted.

## How big are the bumps?

| | Size |
| --- | --- |
| Earth's radius | 6,371 km |
| Equatorial bulge from spin (already in the ellipsoid) | about 21 km |
| Geoid range around the ellipsoid | -107 m to +85 m |

The geoid's bumps are under 0.002 % of the Earth's radius.

## Why anyone cares: a full GPS example

GPS measures height from the **ellipsoid** (`h`). Maps, floods and construction
use height above **sea level** (`H`):

```
H = h - N
```

Take a receiver on the shore near Kanyakumari, the southern tip of India. The
position is a made-up example; `N` is the real EGM96 value there.

**1. Satellites give a point in space.** The receiver solves its distances to the
satellites for X, Y, Z, measured from the Earth's centre:

```
X = 1,361,473.32 m    Y = 6,166,671.49 m    Z = 890,308.47 m
```

**2. Convert to latitude, longitude and ellipsoid height:**

```
lat = 8.0780 N    lon = 77.5500 E    h = -93.56 m
```

**3. Look up the geoid height** at that latitude and longitude:

```
N = -98.56 m
```

**4. Correct the height:**

```
H = h - N = -93.56 - (-98.56) = +5.00 m
```

You are **5 m above the sea**. Without step 4 you would read 93.56 m *below* it.

### The same thing in code

Run from this folder with `.venv/bin/python`:

```python
from pyproj import Transformer
from geoid import Geoid

to_geodetic = Transformer.from_crs("EPSG:4978", "EPSG:4979", always_xy=True)
lon, lat, h = to_geodetic.transform(1361473.32, 6166671.49, 890308.47)
N = float(Geoid().sample(lon, lat))
print(f"h = {h:.2f}  N = {N:.2f}  H = {h - N:.2f}")
# h = -93.56  N = -98.56  H = 5.00
```

### What a receiver actually outputs

Most receivers do steps 1-4 internally. A standard NMEA `GGA` message for this
point looks like:

```
$GPGGA,063000.00,0804.6800,N,07733.0000,E,1,09,0.9,5.0,M,-98.6,M,,*44
                                                   ^^^   ^^^^^
                                                    H      N
```

`5.0` is the height above sea level and `-98.6` is the geoid height, so
`h = H + N = -93.6 m`. A receiver's built-in geoid table is often coarser than
this one, so its `N` can differ slightly.

### The sign matters by location

The same `H = 5 m` gives very different raw GPS heights:

| Place | `N` | `h = H + N` |
| --- | --- | --- |
| Kanyakumari | -98.56 m | -93.56 m |
| London | +45.96 m | +50.96 m |

### Water follows `H`, not `h`

`N` changes from place to place. It is -92.25 m at Chennai and -86.42 m at
Bengaluru. If a point in each city had the **same** `h`, the Chennai point would
be **5.83 m higher** above sea level:

```
H_chennai - H_bengaluru = N_bengaluru - N_chennai = -86.42 - (-92.25) = 5.83 m
```

GPS alone would call them level, yet water would flow from the first towards the
second. (The two cities' real ground heights differ by far more; this isolates
the geoid's effect.) Canals, pipelines and flood maps therefore need `H`.
