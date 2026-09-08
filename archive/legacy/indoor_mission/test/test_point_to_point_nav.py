import numpy as np

from indoor_mission.point_to_point_nav import astar, inflate_obstacles


def test_astar_detours_around_wall():
    wall = {(2, y) for y in range(4)}
    path = astar(wall, 5, 5, (0, 2), (4, 2))
    assert path[0] == (0, 2)
    assert path[-1] == (4, 2)
    assert not wall.intersection(path)
    assert (2, 4) in path


def test_astar_reports_blocked_goal():
    assert astar({(3, 3)}, 5, 5, (0, 0), (3, 3)) == []


def test_inflation_uses_requested_radius():
    grid = np.zeros((7, 7), dtype=np.int8)
    grid[3, 3] = 100
    inflated = inflate_obstacles(grid.ravel(), 7, 7, 50, True, 2)
    assert inflated[3, 3]
    assert inflated[3, 1]
    assert not inflated[0, 0]


def test_unknown_cells_can_be_free_or_blocked():
    grid = np.zeros((3, 3), dtype=np.int8)
    grid[1, 1] = -1
    assert inflate_obstacles(grid.ravel(), 3, 3, 50, True, 0)[1, 1]
    assert not inflate_obstacles(grid.ravel(), 3, 3, 50, False, 0)[1, 1]
