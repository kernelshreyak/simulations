# GPU Crowd Simulation

A real-time 2-D pedestrian simulator with GPU-instanced 3-D cylinder visuals. It is designed for the 12 GB NVIDIA RTX 3060: simulation state remains in CuPy arrays on CUDA, and one ModernGL instanced draw renders the crowd. Cylinders are visual only—there is no 3-D rigid-body collision system.

## Install and run

Use Python 3.11 or 3.12: this checkout’s system Python 3.14 may not yet have a compatible CuPy CUDA wheel. The NVIDIA driver must be installed (the CUDA toolkit itself is not normally required for CuPy wheels).

```bash
cd crowd_simulation
python3.12 -m venv .venv
. .venv/bin/activate
pip install -r requirements.txt
python main.py --agents 20000 --scenario evacuation
python main.py --agents 100000 --scenario counterflow
python main.py --benchmark
pytest -q
```

Controls: drag left mouse to orbit, scroll to zoom, `WASD` to pan, `T` for top-down view, and `Esc` to exit.

## GUI control panel

The in-window panel lets you choose **Evacuation** or **Counterflow** from a single-selection dropdown, set the population from 1,000 to 100,000, and apply the selection with **Apply / restart**. Applying replaces the current scenario and its GPU state, so only one scenario is ever active. The panel also provides pause/resume, camera reset and top-down controls, plus live sliders for timestep, desired speed, repulsion, contact stiffness, and maximum speed.

Performance information is shown directly in the panel: active and evacuated agents, simulation rate, rendering FPS, simulation/render/transfer time, average speed, and average neighbor count. Expensive GPU reductions remain throttled by `stats_interval`.

## Model

For each active agent, all float data is structure-of-arrays (`x`, `y`, `vx`, `vy`, radius, desired speed, goal, group, active). Semi-implicit Euler does:

`v(t+dt) = clamp(v(t) + a dt)` and `p(t+dt) = p(t) + v(t+dt) dt`.

The acceleration is a goal relaxation term plus local social/contact repulsion and wall/obstacle force:

`a_goal = (v_desired - v) / tau`

`f_ij = A exp((r_i+r_j-d_ij)/B) n_ij + k max(r_i+r_j-d_ij, 0) n_ij`.

Finite epsilon handling, acceleration clamps, velocity clamps, and the overlap contact term prevent numerical blow-ups. In evacuation, an east-wall aperture is an exit and agents flip an `active` mask rather than being deleted. Counterflow uses two groups with opposing shared endpoints. The simple shared waypoint initialization avoids sending evacuation starts directly through pillars; a future flow field can replace it without altering the local solver.

## Spatial grid

Every step maps agent positions to a uniform cell about the interaction radius wide. CuPy sorts cell IDs, then `searchsorted` creates start/end ranges for every cell. The CUDA kernel scans its 3×3 cell neighborhood, never an N×N matrix. It caps processing at 96 occupants per cell to make worst-case frame time bounded; ordinary distributions yield approximate `O(N*k)` work where `k` is local density. The `tests/test_grid.py` diagnostic checks grid boundaries, no self interaction, and goal motion. Add a CPU brute-force comparator before materially changing the grid/kernel.

## Rendering and transfer boundary

`rendering/renderer.py` creates one low-poly (10-sided) base cylinder mesh and a single instanced VAO. Every agent has only six instance scalars; the vertex shader rotates, scales, and positions the shared mesh. There is one crowd draw call, never one draw per pedestrian. Environment lines are a separate static draw.

The default transfer layer is intentionally isolated in `Crowd.instance_data()`. It performs one contiguous, batched CuPy-to-host transfer per rendered frame then a dynamic OpenGL buffer update. Python CUDA/OpenGL interop is platform/context fragile across CuPy, GLFW, and ModernGL, so this robust fallback is preferable for a runnable project. Replacing that method and the instance buffer write with registered CUDA-GL-buffer interop is the appropriate next optimization for 100k at high refresh rates. Simulation itself remains GPU-resident; HUD reductions run only about 3 Hz.

## Profiling and benchmark

`--benchmark` runs warmup then 50 synchronized GPU simulation steps for 1k, 10k, 25k, 50k, and 100k agents, reporting actual timing, VRAM use, and neighbor count—no values are fabricated. It measures simulation only because headless contexts cannot reliably measure the interactive ModernGL display path. In interactive mode, the GUI reports simulation, rendering, and transfer timing separately. Use Nsight Systems/Compute to investigate kernel launches, sorting, and memory traffic before changing the fused kernel.

## RTX 3060 notes, limitations, and next work

The code uses `float32`, contiguous SoA data, a fused force/integration RawKernel, and avoids per-agent Python loops. The sorted-grid implementation is simple and robust, but `argsort` and the CPU display transfer can dominate at 100k. Obstacles are circles and walls are a rectangular room; navigation is waypoint-level, not global pathfinding. The visible floor is currently a room outline rather than a shaded plane, and distant-agent LOD is deferred until cylinder instancing is profiled correct. Useful next steps: CUDA–OpenGL buffer interop, a GPU flow field shared per exit, grid-based obstacle routing, adaptive LOD/impostors, asynchronous PBO transfers, and pair-force symmetry optimization.
