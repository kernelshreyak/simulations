# Simulations Repository

This repository is a collection of small to medium simulation projects built for learning, experimentation, and discussion. It spans physics, markets, agent-based systems, probability, transport, cellular systems, and interactive browser demos.

The codebase is best understood as a simulation playground rather than a single packaged application. Most folders contain standalone scripts, notebooks, or scene files that explore one idea at a time. That makes the repository useful for learners who want examples they can run, modify, and extend.

## Who This Is For

- Learners who want concrete simulation examples across different domains
- Mentees looking for project ideas to study, critique, or build on
- Educators who want lightweight reference material for discussion or demos
- Developers interested in experimenting with numerical models, agents, visualization, or interactive simulations

## What You Will Find

The repository is organized by topic rather than framework:

| Folder | Focus |
| --- | --- |
| `agent_based_models/` | NetLogo-style agent-based models such as fire spread, segregation, and market behavior |
| `agentic_gametheory/` | LLM-agent experiments around game theory |
| `cellular_simulation/` | Simple biological or growth-oriented simulations |
| `molecular_simulation/` | Chemistry-oriented data and visualization experiments |
| `discrete_event/` | Queueing and event-driven systems such as refueling simulations |
| `cellular_automata/` | Cellular automata and social simulation experiments |
| `crowd_simulation/` | Real-time GPU pedestrian crowd simulator (CuPy/CUDA) with evacuation and counterflow scenarios |
| `geoid_visualization/` | Interactive 2D and 3D views of the Earth's EGM96 geoid, with an explainer |
| `math_visualizations/` | Mathematical visualizations and projection-related code |
| `web_simulations/` | Browser-based interactive simulations such as particle systems and fractal trees |
| `robot_world/` | A Pygame-based agent world where an LLM parses commands into movement, inventory, and object actions |
| `market_simulation/` | Market dynamics, repayment models, and agent-based market experiments |
| `monte_carlo/` | Stochastic simulations, including a wealth/lifetime outcome model |
| `modelica_models/` | Modelica-based mechanical simulations, including pendulum and multi-link robot examples |
| `pathsim_simulation/` | PathSim experiments for a nonlinear diode circuit and switched bouncing ball |
| `network_simulation/` | Network behavior and adaptation experiments |
| `gpu_simulator/` | A visual CUDA teaching simulator that shows CTA scheduling, SM residency, warps, lanes, and memory spaces |
| `particle_simulation/` | Particle systems, including a GPU/OpenGL-oriented subproject |
| `physics_simulation/` | General mechanics and MuJoCo-based simulations |
| `python_physics/` | 2013–2016 Classic VPython originals and a modern Taichi/PyVista electron gas port |
| `probability_experiments/` | Probability and distribution-focused scripts in MATLAB/Octave style |
| `numerical_computation/` | Numerical and visualization experiments |
| `transport_simulation/` | Transport and multi-agent movement simulations |
| `visualizations_manim/` | Manim-based mathematical or physical visualizations |

There are also a few standalone files at the repository root:

- `myplant.py` is a separate utility script for plant care tracking
- `requirements.txt` captures the shared Python dependencies used by many of the examples
- `REPO_SUMMARY.md` provides a brief generated overview of the repository structure

## Suggested Starting Points

If you are new to the repository, these are good first projects to open:

- `monte_carlo/wealth_monte_carlo.py` for a readable stochastic simulation with generated outputs
- `web_simulations/bouncing-particles.html` for a quick browser-based interactive example
- `gpu_simulator/` for an interactive way to study CUDA execution concepts visually
- `physics_simulation/mujoco/box_rain.py` for physics simulation with MuJoCo
- `market_simulation/marketsim.py` for a simple economic system model
- `cellular_automata/game.py` for classic rule-based emergent behavior
- `crowd_simulation/` for large-scale crowd dynamics on an NVIDIA GPU
- `geoid_visualization/` for exploring real geodetic data on rotatable maps and globes
- `robot_world/robot-llm.py` for an LLM-driven command parser tied to a sprite-based world

## Setup

The repository is mainly Python-based, with some JavaScript, C/C++, notebook, and MATLAB-style files. A single environment will not perfectly cover every folder, but this is a practical starting point for the Python projects:

```bash
uv venv --python 3.12 .venv   # Taichi has no wheels for Python 3.14 yet
source .venv/bin/activate
uv pip install -r requirements.txt
```

Notes:

- Some subprojects have their own local requirements or external dependencies
- MuJoCo-based examples require MuJoCo to be installed and working on your machine
- Modelica examples under `modelica_simulations/` need a Modelica toolchain such as OpenModelica or Dymola to simulate and visualize the `.mo` files
- GPU/OpenGL examples under `particle_simulations/gpu_particle_sim/` require a native toolchain and graphics libraries
- The CUDA teaching visualizer under `gpu_simulator/` is easiest to run with `uv run --with pygame ...`
- Notebook-based work is easiest to explore in Jupyter

## Running Simulations

Most projects are run directly from their folder. Examples:

```bash
python monte_carlo/wealth_monte_carlo.py
python physics_simulation/mujoco/box_rain.py
python cellular_automata/game.py
python market_simulation/cc_repayment.py
```

For the CUDA teaching simulator:

```bash
uv run --with pygame python -m gpu_simulator
```

The crowd and geoid simulations have their own requirements. Set them up as
described in [crowd_simulation/README.md](crowd_simulation/README.md) (needs an
NVIDIA GPU) and [geoid_visualization/README.md](geoid_visualization/README.md).

For Modelica examples, open the `.mo` files in a Modelica environment and simulate the desired model:

```text
modelica_simulations/SimplePendulum.mo
modelica_simulations/Pendulum3D.mo
modelica_simulations/ThreeLinkRobot.mo
```

For browser-based demos, open the HTML file in a browser:

```bash
xdg-open javascript-simulations/bouncing-particles.html
```

## How To Use This Repository As a Learner

A useful pattern is:

1. Pick one folder that matches your interests
2. Run the simplest script in that folder
3. Change one parameter and observe the effect
4. Write down what the model assumes and what it ignores
5. Extend it with one new rule, visualization, or constraint

This repository is especially useful when treated as a set of study cases rather than as finished products.

If you want to understand GPU execution, `gpu_simulator/` is one of the few
projects here that is explicitly pedagogical. It is designed to help you build
intuition for CUDA concepts such as blocks, warps, SM residency, shared memory,
and the distinction between per-thread registers and CTA-local state.

## Expectations and Limitations

- Code quality and maturity vary across folders
- Some projects are exploratory or work-in-progress
- Interfaces and conventions are not fully standardized across the repository
- Not every simulation has a dedicated README or complete documentation yet

That said, the collection is valuable precisely because it shows a wide range of modeling styles and implementation approaches in one place.

## For Mentors and Collaborators

This repository can support:

- simulation code reviews
- discussion around modeling assumptions
- project-based learning
- extensions into research prototypes or course assignments

Good mentoring exercises include asking learners to:

- explain the state variables and update rules in a script
- identify unrealistic assumptions
- compare deterministic and stochastic approaches
- add instrumentation, plots, or validation checks
- refactor one standalone script into reusable components

## Repository Status

This is an active learning repository and will continue to evolve as new simulation ideas are added.
