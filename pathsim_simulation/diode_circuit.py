"""Half-wave diode rectifier with a nonlinear algebraic feedback loop.

Run with ``python pathsim_simulation/diode_circuit.py`` after installing the
repository requirements. The circuit and parameters follow the PathSim 0.34.0
diode circuit example.
"""

import numpy as np
import matplotlib.pyplot as plt

from pathsim import Connection, Simulation
from pathsim.blocks import Adder, Amplifier, Function, Scope, Source


# Circuit parameters
RESISTANCE = 1_000.0  # ohms
SATURATION_CURRENT = 1e-12  # amps
THERMAL_VOLTAGE = 0.026  # volts


def diode_current(voltage):
    """Return diode current, clipping the exponential for numerical stability."""
    exponent = np.clip(voltage / THERMAL_VOLTAGE, None, 23)
    return SATURATION_CURRENT * (np.exp(exponent) - 1)


def source_voltage(time):
    """Five volt, one hertz sinusoidal source."""
    return 5.0 * np.sin(2 * np.pi * time)


def main():
    source = Source(source_voltage)
    diode = Function(diode_current)
    resistor = Amplifier(-RESISTANCE)
    kvl = Adder()
    voltage_scope = Scope(labels=["source voltage", "diode voltage"])
    current_scope = Scope(labels=["diode current"])

    blocks = [source, diode, resistor, kvl, voltage_scope, current_scope]
    connections = [
        Connection(source, kvl[0], voltage_scope[0]),
        Connection(kvl, diode, voltage_scope[1]),
        Connection(diode, resistor, current_scope),
        Connection(resistor, kvl[1]),
    ]

    simulation = Simulation(
        blocks, connections, dt=0.01, tolerance_fpi=1e-12
    )
    simulation.run(duration=2.0)

    time, [current] = current_scope.read()
    _, [source_v, diode_v] = voltage_scope.read()

    fig, axes = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
    axes[0].plot(time, source_v, label="source")
    axes[0].plot(time, diode_v, label="diode")
    axes[0].set_ylabel("Voltage [V]")
    axes[0].legend()
    axes[1].plot(time, current * 1_000)
    axes[1].set_xlabel("Time [s]")
    axes[1].set_ylabel("Diode current [mA]")
    for axis in axes:
        axis.grid(True, alpha=0.3)
    fig.suptitle("Half-wave diode rectifier")
    fig.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
