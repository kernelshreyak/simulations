# PathSim experiments

Small standalone experiments based on the [PathSim v0.34.0 examples](https://docs.pathsim.org/pathsim/v0.34.0/examples).

Install the repository requirements, then run either example from the repo root:

```bash
python pathsim_simulation/diode_circuit.py
python pathsim_simulation/switched_bouncing_ball.py
```

- `diode_circuit.py` models a sinusoidal source, resistor, and nonlinear diode. It plots source/diode voltages and diode current.
- `switched_bouncing_ball.py` models drag, bounces at two heights, and switches off table-bounce tracking after ten events.
