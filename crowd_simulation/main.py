#!/usr/bin/env python3
"""Interactive GPU crowd simulation and headless benchmark entry point."""
import argparse
import time

from config import Config
from simulation.crowd import Crowd
from simulation.scenarios import make_scenario


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--agents", type=int, default=20_000)
    parser.add_argument(
        "--scenario", choices=("evacuation", "counterflow"), default="evacuation"
    )
    parser.add_argument("--benchmark", action="store_true")
    return parser.parse_args()


def create_window():
    import glfw

    if not glfw.init():
        raise RuntimeError("GLFW could not initialize (a desktop display is required).")
    glfw.window_hint(glfw.CONTEXT_VERSION_MAJOR, 3)
    glfw.window_hint(glfw.CONTEXT_VERSION_MINOR, 3)
    glfw.window_hint(glfw.OPENGL_PROFILE, glfw.OPENGL_CORE_PROFILE)
    window = glfw.create_window(1280, 800, "GPU Crowd Simulation", None, None)
    if not window:
        glfw.terminate()
        raise RuntimeError("Could not create an OpenGL 3.3 window.")
    glfw.make_context_current(window)
    glfw.swap_interval(0)
    return window


def main():
    args = parse_args()
    cfg = Config(agent_count=args.agents)
    if args.benchmark:
        from profiling.benchmark import run

        run(cfg, args.scenario)
        return

    try:
        import glfw

        window = create_window()
    except ImportError as exc:
        raise SystemExit(f"Install requirements first: {exc}") from exc

    from rendering.gui import ControlPanel
    from rendering.renderer import Renderer

    scenario = args.scenario
    initial = make_scenario(scenario, args.agents, cfg)
    crowd = Crowd(cfg, initial, scenario=scenario)
    renderer = Renderer(window, cfg, args.agents, initial["obstacles"])
    gui = ControlPanel(window, scenario, args.agents)
    mouse = [False, 0.0, 0.0]

    def key_callback(win, key, scancode, action, mods):
        gui.backend.keyboard_callback(win, key, scancode, action, mods)
        if action == glfw.PRESS and key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(win, True)
        if not gui.wants_keyboard and action == glfw.PRESS and key == glfw.KEY_T:
            renderer.camera.top = not renderer.camera.top

    def mouse_button_callback(win, button, action, mods):
        if button == glfw.MOUSE_BUTTON_LEFT and not gui.wants_mouse:
            mouse[0] = action == glfw.PRESS
            mouse[1], mouse[2] = glfw.get_cursor_pos(win)
        elif button == glfw.MOUSE_BUTTON_LEFT and action == glfw.RELEASE:
            mouse[0] = False

    def cursor_callback(win, x, y):
        gui.backend.mouse_callback(win, x, y)
        if mouse[0] and not gui.wants_mouse:
            renderer.camera.yaw += (x - mouse[1]) * 0.006
            renderer.camera.pitch = max(
                0.08, min(1.52, renderer.camera.pitch - (y - mouse[2]) * 0.006)
            )
            mouse[1], mouse[2] = x, y

    def scroll_callback(win, x_offset, y_offset):
        gui.backend.scroll_callback(win, x_offset, y_offset)
        if not gui.wants_mouse:
            factor = 0.88 if y_offset > 0 else 1.14
            renderer.camera.distance = max(
                5.0, min(110.0, renderer.camera.distance * factor)
            )

    glfw.set_key_callback(window, key_callback)
    glfw.set_mouse_button_callback(window, mouse_button_callback)
    glfw.set_cursor_pos_callback(window, cursor_callback)
    glfw.set_scroll_callback(window, scroll_callback)
    glfw.set_char_callback(window, gui.backend.char_callback)
    glfw.set_window_size_callback(window, gui.backend.resize_callback)

    accumulator = 0.0
    last = time.perf_counter()
    stat_last = last
    frames = sim_steps = 0
    stats = {"active": args.agents, "evacuated": 0}
    perf = {
        "sim_fps": 0.0,
        "render_fps": 0.0,
        "sim_ms": 0.0,
        "render_ms": 0.0,
        "transfer_ms": 0.0,
    }

    try:
        while not glfw.window_should_close(window):
            glfw.poll_events()
            now = time.perf_counter()
            elapsed = min(now - last, 0.15)
            last = now

            gui.process_inputs()
            action = gui.draw(cfg, renderer.camera, stats, perf)
            if action is not None:
                scenario = action.scenario
                cfg.agent_count = action.agent_count
                initial = make_scenario(scenario, action.agent_count, cfg)
                crowd = Crowd(cfg, initial, scenario=scenario)
                renderer.reset_scene(action.agent_count, initial["obstacles"])
                stats = {"active": action.agent_count, "evacuated": 0}
                accumulator = 0.0

            if not gui.wants_keyboard:
                pan_speed = 18.0 * elapsed
                if glfw.get_key(window, glfw.KEY_W) == glfw.PRESS:
                    renderer.camera.target[1] += pan_speed
                if glfw.get_key(window, glfw.KEY_S) == glfw.PRESS:
                    renderer.camera.target[1] -= pan_speed
                if glfw.get_key(window, glfw.KEY_A) == glfw.PRESS:
                    renderer.camera.target[0] -= pan_speed
                if glfw.get_key(window, glfw.KEY_D) == glfw.PRESS:
                    renderer.camera.target[0] += pan_speed

            if gui.paused:
                accumulator = 0.0
                steps = 0
            else:
                accumulator += elapsed
                steps = 0
                sim_start = time.perf_counter()
                while accumulator >= cfg.dt and steps < 4:
                    crowd.step()
                    accumulator -= cfg.dt
                    steps += 1
                perf["sim_ms"] = (time.perf_counter() - sim_start) * 1000.0
            sim_steps += steps

            transfer_start = time.perf_counter()
            instance_data = crowd.instance_data()
            perf["transfer_ms"] = (time.perf_counter() - transfer_start) * 1000.0
            render_start = time.perf_counter()
            renderer.render(instance_data)
            perf["render_ms"] = (time.perf_counter() - render_start) * 1000.0
            gui.render()
            glfw.swap_buffers(window)
            frames += 1

            if now - stat_last >= cfg.stats_interval:
                stats = crowd.stats()
                period = now - stat_last
                perf["render_fps"] = frames / period
                perf["sim_fps"] = sim_steps / period
                frames = sim_steps = 0
                stat_last = now
                glfw.set_window_title(
                    window,
                    f"GPU Crowd Simulation - {scenario.title()} - "
                    f"{stats['active']:,} active - {perf['render_fps']:.0f} FPS",
                )
    finally:
        gui.shutdown()
        glfw.terminate()


if __name__ == "__main__":
    main()
