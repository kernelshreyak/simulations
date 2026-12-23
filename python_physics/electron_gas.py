"""Electron beam passing a fixed positive nucleus (Taichi physics, PyVista playback).

Edit the SETTINGS block below, or override the common ones when running:
  python electron_gas.py --view
  python electron_gas.py --view --electrons 100 --speed 12
  python electron_gas.py --view --trail 0        # keep the whole path on screen
"""

import argparse
from pathlib import Path

import numpy as np
import taichi as ti

# ============================== SETTINGS ==============================
# Units are arbitrary and follow the 2016 original.

# --- Electrons at the start ---
NUM_ELECTRONS = 60
START_CENTER = (50.0, -10.0, 0.0)  # middle of the starting box (nucleus is at x = 150)
START_SIZE = (40.0, 90.0, 90.0)    # box width along x, y, z
START_SPEED = 5.0                  # 0 = at rest, 5 = most stay near the nucleus, 15 = most escape
START_DIRECTION = (1.0, 0.0, 0.0)  # same for every electron; +x is right on screen
SEED = 40                          # change for a different random arrangement

# --- Physics ---
K = 3.4                  # Coulomb constant: scales every force
ELECTRON_CHARGE = -1.0
ELECTRON_MASS = 0.1      # lighter electrons bend more
ELECTRON_RADIUS = 0.06
NUCLEUS_CHARGE = 200.0   # larger = stronger pull
NUCLEUS_RADIUS = 1.2
NUCLEUS_POS = (150.0, -10.0, 0.0)

# --- Time ---
STEPS = 5000             # total simulated time = STEPS * DT
DT = 0.01
SAVE_EVERY = 5           # steps per saved frame; larger = faster playback
STEP_FRACTION = 0.02     # smaller = more accurate close passes, but slower

# --- Display ---
FPS = 60
TRAIL_LENGTH = 200       # in saved frames; 0 keeps the full path
VIEW_RADIUS = 125.0      # distance around the nucleus kept in view; larger = zoomed out
ELECTRON_SIZE = 9        # pixels (drawn much larger than the real radius)
NUCLEUS_SCALE = 2.5      # drawn size relative to NUCLEUS_RADIUS
BACKGROUND = "#101522"
NUCLEUS_COLOR = "#ff4e50"
ELECTRON_COLORS = ["#ffe45c", "#5cc8ff", "#ff8c5a", "#82eb96", "#d796ff"]  # repeated in turn
# ======================================================================


def initial_state(n: int, speed: float) -> tuple[np.ndarray, np.ndarray]:
    """Random positions in the starting box, all with the same velocity."""
    rng = np.random.default_rng(SEED)
    pos = np.array(START_CENTER) + rng.uniform(-0.5, 0.5, (n, 3)) * START_SIZE
    direction = np.array(START_DIRECTION, float)
    direction /= np.linalg.norm(direction)
    # The simulation works relative to the nucleus.
    return pos - NUCLEUS_POS, np.tile(speed * direction, (n, 1))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--electrons", type=int, default=NUM_ELECTRONS)
    parser.add_argument("--steps", type=int, default=STEPS)
    parser.add_argument("--dt", type=float, default=DT)
    parser.add_argument("--stride", type=int, default=SAVE_EVERY, help="Save every Nth timestep")
    parser.add_argument("--backend", choices=("auto", "cuda", "vulkan", "cpu"), default="auto")
    parser.add_argument("--threads", type=int, default=0, help="CPU threads; 0 uses Taichi's default")
    parser.add_argument("--output", type=Path, default=Path("electron_gas.npz"))
    parser.add_argument("--view", action="store_true", help="Open the saved trajectory in PyVista")
    parser.add_argument("--fps", type=int, default=FPS)
    parser.add_argument("--trail", type=int, default=TRAIL_LENGTH, help="Trail length in saved frames; 0 keeps the full path")
    parser.add_argument("--speed", type=float, default=START_SPEED, help="Initial speed of every electron")
    args = parser.parse_args()
    if min(args.electrons, args.steps, args.stride, args.fps) < 1 or args.dt <= 0:
        parser.error("electrons, steps, stride, fps, and dt must be positive")
    if args.trail < 0:
        parser.error("trail must be zero or positive")

    # Use the requested backend, or the first one that works.
    choices = {"cuda": ti.cuda, "vulkan": ti.vulkan, "cpu": ti.cpu}
    candidates = [choices[args.backend]] if args.backend != "auto" else [ti.cuda, ti.vulkan, ti.cpu]
    backend = None
    for arch in candidates:
        try:
            # Vulkan drivers do not reliably support 64-bit floats.
            real = ti.f32 if arch == ti.vulkan else ti.f64
            init_options = {"arch": arch, "log_level": ti.ERROR, "default_fp": real}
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
    pos = ti.Vector.field(3, real, shape=n)  # relative to the nucleus
    vel = ti.Vector.field(3, real, shape=n)
    acc = ti.Vector.field(3, real, shape=n)
    np_real = np.float32 if real == ti.f32 else np.float64
    start_pos, start_vel = initial_state(n, args.speed)
    pos.from_numpy(start_pos.astype(np_real))
    vel.from_numpy(start_vel.astype(np_real))

    # Force strength for each kind of pair: negative attracts, positive repels.
    kqq_nucleus = K * ELECTRON_CHARGE * NUCLEUS_CHARGE
    kqq_electron = K * ELECTRON_CHARGE**2

    # Charges are uniformly charged balls: exact Coulomb outside the radius, and
    # finite inside it, so a head-on pass does not hit a 1/r^2 singularity.
    @ti.func
    def force(delta, kqq, radius):
        s = ti.max(delta.norm(), radius)
        return kqq * delta / (s * s * s)

    @ti.func
    def potential(r, kqq, radius):
        s = ti.max(r, radius)
        # Equals kqq/r outside and kqq(3R^2 - r^2)/(2R^3) inside.
        return kqq * (3 * s * s - r * r) / (2 * s * s * s)

    @ti.func
    def timescale(delta, rel_vel, kqq, radius):
        s = ti.max(delta.norm(), radius)
        return ti.min(ti.sqrt(ELECTRON_MASS * s * s * s / ti.abs(kqq)),
                      s / (rel_vel.norm() + 1e-12))

    @ti.kernel
    def update_acceleration() -> real:
        """Refresh accelerations and return the shortest dynamical time."""
        shortest = ti.cast(1e30, real)
        for i in range(n):
            total = force(pos[i], kqq_nucleus, NUCLEUS_RADIUS)
            tau = timescale(pos[i], vel[i], kqq_nucleus, NUCLEUS_RADIUS)
            for j in range(n):
                if i != j:
                    delta = pos[i] - pos[j]
                    total += force(delta, kqq_electron, 2 * ELECTRON_RADIUS)
                    tau = ti.min(tau, timescale(delta, vel[i] - vel[j], kqq_electron, 2 * ELECTRON_RADIUS))
            acc[i] = total / ELECTRON_MASS
            ti.atomic_min(shortest, tau)
        return shortest

    @ti.kernel
    def kick_drift(h: real):
        """First half of a step: half velocity update, then full position update."""
        for i in range(n):
            vel[i] += 0.5 * h * acc[i]
            pos[i] += h * vel[i]

    @ti.kernel
    def kick(h: real):
        """Second half of a step: finish the velocity update with the new force."""
        for i in range(n):
            vel[i] += 0.5 * h * acc[i]

    @ti.kernel
    def total_energy() -> real:
        """Kinetic plus potential energy; should stay constant."""
        energy = ti.cast(0.0, real)
        for i in range(n):
            e = 0.5 * ELECTRON_MASS * vel[i].norm_sqr()
            e += potential(pos[i].norm(), kqq_nucleus, NUCLEUS_RADIUS)
            for j in range(n):  # each pair is visited twice, hence 0.5
                if i != j:
                    e += 0.5 * potential((pos[i] - pos[j]).norm(), kqq_electron, 2 * ELECTRON_RADIUS)
            energy += e
        return energy

    def advance(dt: float, tau: float) -> float:
        """Velocity Verlet over dt, split into smaller steps during close passes."""
        remaining = dt
        while remaining > 0:
            h = max(STEP_FRACTION * tau, dt / 4096)
            if h >= remaining:
                h, remaining = remaining, 0.0
            else:
                remaining -= h
            kick_drift(h)
            tau = update_acceleration()
            kick(h)
        return tau

    # Run the simulation, saving a frame every few steps.
    frame_steps = [0]
    electron_frames = [pos.to_numpy() + NUCLEUS_POS]
    tau = update_acceleration()
    energies = [total_energy()]
    for step in range(1, args.steps + 1):
        tau = advance(args.dt, tau)
        if step % args.stride == 0 or step == args.steps:
            frame_steps.append(step)
            electron_frames.append(pos.to_numpy() + NUCLEUS_POS)
            energies.append(total_energy())
    drift = np.max(np.abs(np.array(energies) - energies[0])) / abs(energies[0])

    args.output.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.output, electron_positions=np.asarray(electron_frames, np.float32),
                        nucleus_positions=np.tile(np.array(NUCLEUS_POS, np.float32), (len(frame_steps), 1)),
                        energy=np.asarray(energies), step=np.asarray(frame_steps),
                        dt=args.dt, electron_radius=ELECTRON_RADIUS, nucleus_radius=NUCLEUS_RADIUS)
    print(f"Backend: {backend}; saved {len(frame_steps)} frames to {args.output}")
    print(f"Largest total-energy error: {drift:.2e} (relative)")
    if args.view:
        show(args.output, args.fps, args.trail)


def build_scene(path: Path, trail: int, off_screen: bool = False):
    """Return (plotter, draw, frame_count); draw(k) moves the scene to frame k."""
    import pyvista as pv

    with np.load(path) as data:
        electrons, nucleus = data["electron_positions"], data["nucleus_positions"]
        time = data["step"] * float(data["dt"])
    frames, n, _ = electrons.shape
    length = min(trail or frames, frames)
    paths = electrons.transpose(1, 0, 2)  # electron, frame, xyz

    palette = np.array([pv.Color(c).int_rgb for c in ELECTRON_COLORS], np.uint8)
    colors = palette[np.arange(n) % len(palette)]

    # One polyline per electron, oldest point first and fading towards the tail.
    # Before a trail is full, its unused points sit on the starting position.
    lines = np.column_stack((np.full(n, length), np.arange(n * length).reshape(n, length))).ravel()
    trails = pv.PolyData(np.repeat(paths[:, 0], length, axis=0), lines=lines)
    alpha = np.linspace(255 if trail == 0 else 0, 255, length).astype(np.uint8)
    trails["rgba"] = np.column_stack((np.repeat(colors, length, axis=0), np.tile(alpha, n)))
    cloud = pv.PolyData(electrons[0].copy())
    cloud["rgb"] = colors

    plotter = pv.Plotter(window_size=(1000, 800), off_screen=off_screen)
    plotter.set_background(BACKGROUND)
    if length > 1:
        plotter.add_mesh(trails, scalars="rgba", rgba=True, line_width=2, lighting=False)
    plotter.add_points(cloud, scalars="rgb", rgb=True, point_size=ELECTRON_SIZE, render_points_as_spheres=True)
    # Drawn larger than its physical radius so it stays visible.
    ion = plotter.add_mesh(pv.Sphere(radius=NUCLEUS_SCALE * NUCLEUS_RADIUS), color=NUCLEUS_COLOR)
    # Frame the region around the nucleus; escaping electrons may leave it.
    bounds = np.column_stack((nucleus[0] - VIEW_RADIUS, nucleus[0] + VIEW_RADIUS)).ravel()
    plotter.add_mesh(pv.Box(bounds).outline(), color="#3a4560", line_width=1)
    plotter.add_axes()
    label = plotter.add_text("", font_size=10, color="white")
    # Look mostly along +y from slightly above, so +x points right.
    plotter.view_vector((0.25, -1.0, 0.4), viewup=(0, 0, 1))
    plotter.reset_camera(bounds=bounds)
    plotter.camera.zoom(1.3)

    def draw(k: int) -> None:
        window = np.clip(np.arange(k - length + 1, k + 1), 0, None)
        trails.points = paths[:, window].reshape(-1, 3)
        cloud.points = electrons[k].copy()
        ion.position = nucleus[k]
        label.set_text("upper_left", f"Electron beam passing a fixed positive nucleus    t = {time[k]:.2f}\nSpace: pause")

    draw(0)
    return plotter, draw, frames


def show(path: Path, fps: int, trail: int) -> None:
    """Play the saved run in a window, looping until it is closed."""
    plotter, draw, frames = build_scene(path, trail)
    frame = 0
    paused = False

    def toggle_pause() -> None:
        nonlocal paused
        paused = not paused

    def update(_step: int) -> None:
        nonlocal frame
        if not paused:
            frame = (frame + 1) % frames
            draw(frame)  # PyVista renders after each timer callback

    plotter.add_key_event("space", toggle_pause)
    plotter.add_timer_event(max_steps=2_147_483_647, duration=max(1, 1000 // fps), callback=update)
    plotter.show()


if __name__ == "__main__":
    main()
