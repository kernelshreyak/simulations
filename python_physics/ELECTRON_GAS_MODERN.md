# Electron gas: modern port

The original Classic VPython file remains in `old_era_2013_2016/electron gas.py`, with a byte-for-byte copy named `electron gas.py.copy` beside it. The modern port uses Taichi for parallel CPU or supported GPU execution, writes compressed trajectory data, and uses PyVista/VTK for interactive playback.

## Set up with uv

The repository shares one virtual environment in its root folder. From the repository root:

```bash
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python -r requirements.txt
```

Use Python 3.12: Taichi has no wheels for Python 3.14.

## Run

From the repository root:

```bash
.venv/bin/python python_physics/electron_gas.py --view
```

To change the setup, edit the `SETTINGS` block at the top of `electron_gas.py`. The options below override it for one run.

Each electron leaves a fading trail. Press Space to pause, and drag to rotate.

- `--trail N` sets the trail length in saved frames; `--trail 0` keeps the full path on screen.
- `--speed N` sets the initial speed; `--speed 0` starts the electrons at rest, as in the original.
- `--backend cpu --threads 8` forces a CPU run. `auto` tries CUDA, then Vulkan, then CPU.
- `--electrons`, `--steps`, `--stride`, and `--output` control size and trajectory output.

## Physics

- The nucleus is fixed. (The original advances it inside the electron loop.)
- Electrons are attracted to the nucleus and repel each other.
- All electrons start in a box to the left of the nucleus, moving right (+x) at the same speed. The nucleus bends their paths; slower electrons stay bound and faster ones fly past.
- Charges are uniformly charged balls: the force is exact Coulomb outside the radius and stays finite inside it.
- Motion uses velocity Verlet. Each `--dt` is split into smaller steps during close passes. The program prints the largest total-energy error as an accuracy check.
- Runs are chaotic after close passes, so individual late-time paths are not predictable even though energy stays nearly conserved.
