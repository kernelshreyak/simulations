"""Central, deliberately conservative parameters for the 2-D crowd model."""
from dataclasses import dataclass

@dataclass
class Config:
    agent_count: int = 20_000
    dt: float = 1.0 / 60.0
    room_half_extent: float = 25.0
    interaction_radius: float = 2.4
    grid_cell_size: float = 2.4
    agent_radius_mean: float = .28
    agent_radius_variance: float = .035
    desired_speed_mean: float = 1.35
    desired_speed_variance: float = .18
    maximum_speed: float = 2.4
    maximum_acceleration: float = 8.0
    relaxation_time: float = .45
    repulsion_strength: float = 7.0
    repulsion_range: float = .55
    contact_stiffness: float = 55.0
    wall_strength: float = 12.0
    wall_range: float = .45
    max_neighbors_per_cell: int = 96
    cylinder_height: float = 1.7
    stats_interval: float = .35
