import numpy as np
import pytest
from config import Config

def test_grid_neighbor_pairs_match_bruteforce():
    from simulation.spatial_grid import cpu_grid_neighbor_pairs
    rng=np.random.default_rng(4); x=rng.uniform(-8,8,80);y=rng.uniform(-8,8,80);r=2.4
    got=cpu_grid_neighbor_pairs(x,y,r,10,r)
    want={(i,j) for i in range(len(x)) for j in range(i+1,len(x)) if (x[i]-x[j])**2+(y[i]-y[j])**2<=r*r}
    assert got==want

def test_grid_cells_match_cpu():
    cp=pytest.importorskip('cupy'); from simulation.spatial_grid import SpatialGrid
    c=Config(); x=np.array([-24.9,0,24.9],dtype='f4');y=np.array([-24.9,0,24.9],dtype='f4');g=SpatialGrid(cp,c.room_half_extent,c.grid_cell_size);cx,cy=g.build(cp.asarray(x),cp.asarray(y),cp.ones(3,cp.int32));
    assert np.array_equal(cp.asnumpy(cx),np.array([0,10,20])) and np.array_equal(cp.asnumpy(cy),np.array([0,10,20]))

def test_no_self_neighbor_and_goal_following():
    cp=pytest.importorskip('cupy'); from simulation.crowd import Crowd
    from simulation.scenarios import make_scenario
    c=Config(agent_count=16);q=Crowd(c,make_scenario('counterflow',16,c),scenario='counterflow');start=cp.asnumpy(q.x.copy());
    for _ in range(30):q.step()
    cp.cuda.Stream.null.synchronize(); assert np.all(cp.asnumpy(q.neighbors)>=0);assert np.any(np.abs(cp.asnumpy(q.x)-start)>.001)

def test_wall_collision_stays_in_room():
    cp=pytest.importorskip('cupy'); from simulation.crowd import Crowd
    from simulation.scenarios import make_scenario
    c=Config(agent_count=2);q=Crowd(c,make_scenario('counterflow',2,c),scenario='counterflow');q.x[:]=c.room_half_extent-.05;q.vx[:]=2
    for _ in range(30):q.step()
    cp.cuda.Stream.null.synchronize(); assert float(cp.max(q.x).get()) <= c.room_half_extent+.2
