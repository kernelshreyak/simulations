"""Ball with drag, two bounce surfaces, and a bounce-triggered event switch.

Run with ``python pathsim_simulation/switched_bouncing_ball.py`` after
installing the repository requirements. Based on the PathSim 0.34.0 switched
bouncing ball example.
"""

import numpy as np
import matplotlib.pyplot as plt

from pathsim import Connection, Simulation
from pathsim.blocks import Adder, Constant, Function, Integrator, Scope
from pathsim.events import Condition, ZeroCrossing
from pathsim.solvers import RKBS32


def main():
    # Model parameters
    gravity = 9.81
    restitution = 0.95
    drag = 0.2
    initial_height, initial_velocity = 1.0, 10.0

    def friction(velocity):
        return -drag * np.sign(velocity) * velocity**2

    # Position integrates velocity; velocity integrates acceleration.
    position = Integrator(initial_height)
    velocity = Integrator(initial_velocity)
    drag_force = Function(friction)
    acceleration = Adder()
    gravity_block = Constant(-gravity)
    scope = Scope(labels=["height"])

    blocks = [position, velocity, drag_force, acceleration, gravity_block, scope]
    connections = [
        Connection(gravity_block, acceleration[0]),
        Connection(drag_force, acceleration[1]),
        Connection(acceleration, velocity),
        Connection(velocity, position, drag_force),
        Connection(position, scope),
    ]

    # Bounce off the table at x=0.
    def table_height(_time):
        return position()[0]

    def table_bounce(_time):
        height = position()[0]
        speed = velocity()[0]
        position.engine.set(abs(height))
        velocity.engine.set(-restitution * speed)

    table_event = ZeroCrossing(
        func_evt=table_height, func_act=table_bounce, tolerance=1e-4
    )

    # Bounce off a lower floor at x=-5.
    def floor_height(_time):
        return position()[0] + 5

    def floor_bounce(_time):
        height = position()[0]
        speed = velocity()[0]
        position.engine.set(abs(height + 5) - 5)
        velocity.engine.set(-restitution * speed)

    floor_event = ZeroCrossing(
        func_evt=floor_height, func_act=floor_bounce, tolerance=1e-4
    )

    # After ten table bounces, stop tracking table bounces and this switch.
    switch_event = Condition(
        func_evt=lambda *_: len(table_event) >= 10,
        func_act=lambda *_: [table_event.off(), switch_event.off()],
    )

    simulation = Simulation(
        blocks,
        connections,
        events=[table_event, floor_event, switch_event],
        dt=0.01,
        Solver=RKBS32,
        tolerance_lte_abs=1e-6,
        tolerance_lte_rel=1e-4,
    )
    simulation.run(15)

    time, [height] = scope.read()
    fig, axis = plt.subplots(figsize=(9, 4))
    for index, event_time in enumerate(table_event):
        axis.axvline(
            event_time,
            linestyle="--",
            color="gray",
            label="Table bounce" if index == 0 else None,
        )
    for index, event_time in enumerate(floor_event):
        axis.axvline(
            event_time,
            linestyle="-.",
            color="gray",
            label="Floor bounce" if index == 0 else None,
        )
    for index, event_time in enumerate(switch_event):
        axis.axvline(
            event_time,
            color="black",
            label="Switch" if index == 0 else None,
        )
    axis.plot(time, height, label="Height")
    axis.set_xlabel("Time [s]")
    axis.set_ylabel("Height [m]")
    axis.set_title("Switched bouncing ball")
    axis.legend()
    axis.grid(True, alpha=0.3)
    fig.tight_layout()
    plt.show()

    print(f"Table bounces: {len(table_event)}")
    print(f"Floor bounces: {len(floor_event)}")
    print(f"Switch events: {len(switch_event)}")


if __name__ == "__main__":
    main()
