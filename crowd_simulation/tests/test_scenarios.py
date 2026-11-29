import numpy as np

from config import Config
from simulation.scenarios import make_scenario


def test_scenarios_are_independent_and_selectable():
    cfg = Config(agent_count=100)
    evacuation = make_scenario("evacuation", 100, cfg)
    counterflow = make_scenario("counterflow", 100, cfg)
    assert len(evacuation["x"]) == len(counterflow["x"]) == 100
    assert np.all(evacuation["group"] == 0)
    assert set(np.unique(counterflow["group"])) == {0, 1}
    assert not np.array_equal(evacuation["gx"], counterflow["gx"])
