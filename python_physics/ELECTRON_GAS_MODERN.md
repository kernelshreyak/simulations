# Electron gas: modern port

The original Classic VPython file remains in `old_era_2013_2016/electron gas.py`, with a byte-for-byte copy named `electron gas.py.copy` beside it. The modern port uses Taichi for parallel CPU or supported GPU execution, writes compressed trajectory data, and uses PyVista/VTK for interactive playback.

## Set up with uv

From this directory:

```bash
uv venv --python 3.12
uv pip install --python .venv/bin/python -r ../requirements.txt
```

## Run

```bash
uv run --active python electron_gas.py --backend auto --view
```

Use `--backend cpu --threads 8` for an explicit CPU run. `auto` tries CUDA, then Vulkan, then CPU. On an NVIDIA system with a working driver, Taichi can use CUDA; the CPU fallback keeps the same program usable on a laptop. `--electrons`, `--steps`, `--stride`, and `--output` control size and trajectory output. GPU availability depends on the installed system driver and Taichi's supported runtime.

## Port behavior

The original advances the nucleus inside the electron loop; the modern port keeps the nucleus fixed. Electron integration follows the original momentum-then-position update. Only electron-to-nucleus forces are modeled; electrons do not interact with each other. GPU/CPU parallelism applies across independent electron updates.
