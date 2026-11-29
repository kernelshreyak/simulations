"""Dear ImGui control panel layered over the ModernGL simulation view."""
from dataclasses import dataclass

import imgui
from imgui.integrations.glfw import GlfwRenderer


SCENARIOS = ("evacuation", "counterflow")
SCENARIO_LABELS = ("Evacuation", "Counterflow")


@dataclass
class GuiAction:
    scenario: str
    agent_count: int


class ControlPanel:
    def __init__(self, window, scenario, agent_count):
        imgui.create_context()
        imgui.style_colors_dark()
        style = imgui.get_style()
        style.window_rounding = 10.0
        style.frame_rounding = 5.0
        style.grab_rounding = 5.0
        style.window_padding = (14.0, 14.0)
        self.backend = GlfwRenderer(window, attach_callbacks=False)
        self.scenario_index = SCENARIOS.index(scenario)
        self.agent_count = agent_count
        self.paused = False

    @property
    def wants_mouse(self):
        return imgui.get_io().want_capture_mouse

    @property
    def wants_keyboard(self):
        return imgui.get_io().want_capture_keyboard

    def process_inputs(self):
        self.backend.process_inputs()
        imgui.new_frame()

    def draw(self, cfg, camera, stats, perf):
        action = None
        imgui.set_next_window_position(18.0, 18.0)
        imgui.set_next_window_size(350.0, 0.0)
        expanded, _ = imgui.begin(
            "Crowd control",
            None,
            imgui.WINDOW_NO_COLLAPSE | imgui.WINDOW_ALWAYS_AUTO_RESIZE,
        )
        if expanded:
            imgui.text("GPU CROWD LAB")
            imgui.text_disabled("One active scenario at a time")
            imgui.separator()

            changed, self.scenario_index = imgui.combo(
                "Scenario", self.scenario_index, list(SCENARIO_LABELS)
            )
            _, self.agent_count = imgui.slider_int(
                "Agents", self.agent_count, 1_000, 100_000, "%d"
            )
            if imgui.button("Apply / restart", 150.0, 32.0):
                action = GuiAction(
                    SCENARIOS[self.scenario_index], self.agent_count
                )
            imgui.same_line()
            pause_label = "Resume" if self.paused else "Pause"
            if imgui.button(pause_label, 90.0, 32.0):
                self.paused = not self.paused

            imgui.separator()
            imgui.text("DYNAMICS")
            _, cfg.dt = imgui.slider_float("Timestep", cfg.dt, 1 / 120, 1 / 30, "%.4f s")
            _, cfg.desired_speed_mean = imgui.slider_float(
                "Desired speed", cfg.desired_speed_mean, 0.5, 2.2, "%.2f m/s"
            )
            _, cfg.repulsion_strength = imgui.slider_float(
                "Repulsion", cfg.repulsion_strength, 1.0, 20.0, "%.1f"
            )
            _, cfg.contact_stiffness = imgui.slider_float(
                "Contact stiffness", cfg.contact_stiffness, 10.0, 120.0, "%.0f"
            )
            _, cfg.maximum_speed = imgui.slider_float(
                "Maximum speed", cfg.maximum_speed, 1.0, 4.0, "%.2f m/s"
            )

            imgui.separator()
            imgui.text("VIEW")
            _, camera.top = imgui.checkbox("Top-down camera", camera.top)
            if imgui.button("Reset camera"):
                camera.yaw, camera.pitch, camera.distance = .7, .85, 52.0
                camera.target[:] = 0

            imgui.separator()
            imgui.text("LIVE PERFORMANCE")
            imgui.text(f"Active agents       {stats.get('active', 0):,}")
            imgui.text(f"Evacuated           {stats.get('evacuated', 0):,}")
            imgui.text(f"Simulation          {perf.get('sim_fps', 0):6.1f} steps/s")
            imgui.text(f"Rendering           {perf.get('render_fps', 0):6.1f} FPS")
            imgui.text(f"Simulation time     {perf.get('sim_ms', 0):6.2f} ms")
            imgui.text(f"Rendering time      {perf.get('render_ms', 0):6.2f} ms")
            imgui.text(f"Transfer time       {perf.get('transfer_ms', 0):6.2f} ms")
            imgui.text(f"Average speed       {stats.get('average_speed', 0):6.2f} m/s")
            imgui.text(f"Average neighbors   {stats.get('average_neighbors', 0):6.1f}")
            imgui.separator()
            imgui.text_disabled("Drag: orbit  |  Wheel: zoom  |  WASD: pan  |  T: top")
        imgui.end()
        return action

    def render(self):
        imgui.render()
        self.backend.render(imgui.get_draw_data())

    def shutdown(self):
        self.backend.shutdown()
        imgui.destroy_context()
