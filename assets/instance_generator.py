import random
from collections import deque
from typing import TypeAlias

import numpy as np

from pypull.mapf_utils import get_grid, get_neighbors

# y, x
Grid: TypeAlias = np.ndarray
Coord: TypeAlias = tuple[int, int]
Config: TypeAlias = list[Coord]


def _grow_connected_component(
    grid: Grid, start: Coord, size: int, allowed: set[Coord]
) -> set[Coord] | None:
    if start not in allowed:
        return None

    subset = {start}
    queue = deque([start])

    while queue and len(subset) < size:
        u = queue.popleft()
        for v in get_neighbors(grid, u):
            if v in allowed and v not in subset:
                subset.add(v)
                queue.append(v)
                if len(subset) >= size:
                    break

    return subset if len(subset) == size else None


def find_two_connected_subsets(
    map_file: str, i: int, max_trials: int = 200
) -> tuple[list[Coord], list[Coord]]:
    if i <= 0:
        raise ValueError("i must be a positive integer")

    grid = get_grid(map_file)
    open_cells = {tuple(pt) for pt in np.argwhere(grid)}
    open_cells_list = list(open_cells)

    if len(open_cells) < i:
        raise ValueError(
            f"map has too few open cells ({len(open_cells)}) for a subset of size {i}"
        )

    for _ in range(max_trials):
        first_start = random.choice(open_cells_list)
        first = _grow_connected_component(grid, first_start, i, open_cells)
        if first is None:
            continue

        second_start = random.choice(open_cells_list)
        second = _grow_connected_component(grid, second_start, i, open_cells)
        if second is None:
            continue

        return list(first), list(second)

    raise RuntimeError(
        f"failed to find two connected subsets of size {i} within {max_trials} trials"
    )


def generate_scen_files(
    map_file: str,
    agent_counts: list[int],
    max_trials: int = 200,
):
    grid = get_grid(map_file)

    for n_agents in agent_counts:
        if n_agents <= 0:
            raise ValueError("agent count must be positive")

        starts, goals = find_two_connected_subsets(
            map_file=map_file,
            i=n_agents,
            max_trials=max_trials,
        )

        scen_file = f"{map_file.removesuffix('.map')}-{n_agents}.scen"

        with open(scen_file, "w") as f:
            f.write("version 1\n")
            for idx, (start, goal) in enumerate(zip(starts, goals), start=1):
                line = (
                    f"{idx}\t{map_file}\t{grid.shape[1]}\t{grid.shape[0]}\t"
                    f"{start[1]}\t{start[0]}\t{goal[1]}\t{goal[0]}\t0\n"
                )
                f.write(line)
