"""Portable Taichi electron gas simulation with optional PyVista playback.

Examples:
  python electron_gas.py --backend cpu --steps 5000
  python electron_gas.py --backend auto --view
"""

import argparse
from pathlib import Path

import numpy as np
import taichi as ti


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--electrons", type=int, default=10)
    parser.add_argument("--steps", type=int, default=5000)
    parser.add_argument("--dt", type=float, default=0.01)
    parser.add_argument("--stride", type=int, default=5, help="Save every Nth timestep")
    parser.add_argument("--backend", choices=("auto", "cuda", "vulkan", "cpu"), default="auto")
    parser.add_argument("--threads", type=int, default=0, help="CPU threads; 0 uses Taichi's default")
    parser.add_argument("--output", type=Path, default=Path("electron_gas.npz"))
    parser.add_argument("--view", action="store_true", help="Open the saved trajectory in PyVista")
    parser.add_argument("--fps", type=int, default=60)
    args = parser.parse_args()
    if min(args.electrons, args.steps, args.stride, args.fps) < 1 or args.dt <= 0:
        parser.error("electrons, steps, stride, fps, and dt must be positive")

    choices = {"cuda": ti.cuda, "vulkan": ti.vulkan, "cpu": ti.cpu}
    candidates = [choices[args.backend]] if args.backend != "auto" else [ti.cuda, ti.vulkan, ti.cpu]
    backend = None
    for arch in candidates:
        try:
            init_options = {"arch": arch, "log_level": ti.ERROR}
            if args.threads > 0:
                init_options["cpu_max_num_threads"] = args.threads
            ti.init(**init_options)
            backend = arch
            break
        except Exception as exc:
            print(f"Backend {arch} unavailable: {exc}")
    if backend is None:
        raise RuntimeError("No Taichi backend available; try --backend cpu")

    n = args.electrons
    pos = ti.Vector.field(3, ti.f32, shape=n)
    momentum = ti.Vector.field(3, ti.f32, shape=n)
    center = ti.Vector.field(3, ti.f32, shape=())
    # Electrons start behind the fixed positive charge, on its positive-x side.
    rng = np.random.default_rng(40)
    initial_pos = np.column_stack((rng.uniform(190, 245, n),
                                   rng.uniform(-45, 25, n),
                                   rng.uniform(-35, 35, n))).astype(np.float32)
    pos.from_numpy(initial_pos)
    momentum.from_numpy(np.zeros((n, 3), np.float32))
    center[None] = (150, -10, 0)

    # define
    K = 3.4
    q_e = -1
    q_n = 200

    @ti.kernel
    def advance(dt: ti.f32):
        nucleus = center[None]
        for i in range(n):
            delta = nucleus - pos[i]
            r2 = delta.dot(delta)
            if r2 > 1.0e-8:
                force = -q_e *K * q_n * delta / (r2 * ti.sqrt(r2))
                momentum[i] += force * dt
                pos[i] += momentum[i] / 0.1 * dt

    frame_steps = [0]
    electron_frames = [pos.to_numpy()]
    nucleus_frames = [center[None]]
    for step in range(1, args.steps + 1):
        advance(args.dt)
        if step % args.stride == 0 or step == args.steps:
            frame_steps.append(step)
            electron_frames.append(pos.to_numpy())
            nucleus_frames.append(center[None])

    args.output.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.output, electron_positions=np.asarray(electron_frames),
                        nucleus_positions=np.asarray(nucleus_frames), step=np.asarray(frame_steps),
                        dt=args.dt, electron_radius=0.06, nucleus_radius=1.2)
    print(f"Backend: {backend}; saved {len(frame_steps)} frames to {args.output}")
    if args.view:
        show(args.output, args.fps)


def show(path: Path, fps: int) -> None:
    import pyvista as pv

    with np.load(path) as data:
        electrons, nucleus = data["electron_positions"], data["nucleus_positions"]
    cloud = pv.PolyData(electrons[0].copy())
    ion = pv.PolyData(nucleus[:1].copy())
    plotter = pv.Plotter(window_size=(1000, 800))
    plotter.set_background("#101522")
    plotter.add_points(cloud, color="#ffe45c", point_size=18, render_points_as_spheres=True)
    plotter.add_points(ion, color="#ff4e50", point_size=30, render_points_as_spheres=True)
    plotter.add_axes()
    plotter.add_text("Electron gas · Classic VPython model")
    plotter.camera_position = "iso"
    frame = 0

    def update(_step: int) -> None:
        nonlocal frame
        cloud.points = electrons[frame].copy()
        ion.points = nucleus[frame:frame + 1].copy()
        frame = (frame + 1) % len(electrons)
        plotter.render()

    plotter.add_timer_event(max_steps=2_147_483_647, duration=max(1, 1000 // fps), callback=update)
    plotter.show()


if __name__ == "__main__":
    main()
