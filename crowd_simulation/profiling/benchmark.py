import time
from simulation.scenarios import make_scenario
from simulation.crowd import Crowd

def run(cfg, scenario):
    """Simulation benchmark only; rendering timing needs a visible GL context."""
    print('agents | sim ms/step | FPS | VRAM MiB | avg neighbors')
    for n in (1_000,10_000,25_000,50_000,100_000):
        initial=make_scenario(scenario,n,cfg); crowd=Crowd(cfg,initial,scenario=scenario)
        for _ in range(10): crowd.step()
        crowd.cp.cuda.Stream.null.synchronize(); start=time.perf_counter()
        for _ in range(50): crowd.step()
        crowd.cp.cuda.Stream.null.synchronize(); ms=(time.perf_counter()-start)*1000/50
        free,total=crowd.cp.cuda.runtime.memGetInfo(); used=(total-free)/1024**2; s=crowd.stats()
        print(f'{n:6d} | {ms:11.3f} | {1000/ms:5.1f} | {used:8.1f} | {s["average_neighbors"]:13.2f}')
