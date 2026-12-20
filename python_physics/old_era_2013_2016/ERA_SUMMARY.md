# Python physics simulations (2013–2016)

These are small VPython classroom/research simulations written between 2013 and 2016. The source files are retained as historical originals. Most use the desktop **Classic VPython** API: `from visual import *`, 3D primitives such as `sphere`, `vector`, and `color`, and `rate()` to pace an animation. `EM oscillator.py` also uses the old `visual.graph` API.

## Files

| File | Subject |
| --- | --- |
| `acc.py` | Acceleration (very short script) |
| `atomic.py` | Atomic model |
| `biotsavart.py` | Biot–Savart law |
| `electron gas.py` | Electrons interacting with a nucleus; modern port is [`../electron_gas.py`](../electron_gas.py) |
| `EM oscillator.py` | Electromagnetic oscillator and graph |
| `forcefield.py` | Force field |
| `kinematics.py` | Kinematics |
| `lorentz.py` | Lorentz force |
| `multi agent simulation.py` | Multiple moving agents |
| `particle in a box.py` | Particle in a box |
| `planetary.py` | Planetary motion |
| `proton-neutron interaction.py` | Proton/neutron interaction |
| `rotation.py` | Rotation |
| `spring.py` | Spring motion |
| `wave.py` | Wave motion |
| `GPL v2.pdf` | License copy included with the collection |

## Running the originals

These files target Classic VPython 6-era desktop Visual, not current browser/GlowScript VPython. Classic VPython is discontinued and has native graphics dependencies; the historic Linux installation path targeted Python 2.7. A current `uv` installation on Linux may not provide that interpreter or a compatible Classic VPython package. Keep a suitable archived/legacy environment isolated from the modern port if exact original execution is needed.

## Porting notes

Preserve each original source file. Create modern ports separately, document behavior changes, and compare against the original equations and parameters. The electron-gas original has 10 electrons, dt=0.01, tmax=50, and K=3.4. It updates the nucleus once per electron inside the inner loop; the modern port instead keeps the nucleus fixed and models only electron-to-nucleus attraction.
