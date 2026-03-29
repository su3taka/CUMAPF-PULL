import numpy as np
import networkx as nx
from .dist_table_cumapf import DistTable
from .mapf_utils import get_grid, get_scenario, is_valid_coord


def bottleneck_matching_via_disttable(grid, starts, goals) -> int:
    n = len(starts)
    dist_matrix = np.full((n, n), grid.size, dtype=int)

    # Set of traversable cells
    U = {coord for coord in np.ndindex(grid.shape) if is_valid_coord(grid, coord)}

    # Build a DistTable for each goal and get distances from all starts
    for j, goal in enumerate(goals):
        dt = DistTable(grid)
        dt.reset(goal)
        dt.run_bfs(U)
        for i, start in enumerate(starts):
            dist_matrix[i, j] = dt.get(start)

    # Sort the unique distance values
    unique_dists = np.unique(dist_matrix)
    unique_dists.sort()

    def can_match(threshold: int):
        G = nx.Graph()

        # Explicitly add all nodes (this is important)
        for i in range(n):
            G.add_node(f"s_{i}")
        for j in range(n):
            G.add_node(f"g_{j}")

        # Add edges only for distances up to the threshold
        for i in range(n):
            for j in range(n):
                if dist_matrix[i, j] <= threshold:
                    G.add_edge(f"s_{i}", f"g_{j}")

        matching = nx.algorithms.bipartite.maximum_matching(
            G, top_nodes={f"s_{i}" for i in range(n)}
        )
        return len(matching) // 2 == n

    # Find the minimum bottleneck distance by binary search
    low, high = 0, len(unique_dists) - 1
    best_threshold = unique_dists[-1]

    while low <= high:
        mid = (low + high) // 2
        threshold = unique_dists[mid]
        if can_match(threshold):
            best_threshold = threshold
            high = mid - 1
        else:
            low = mid + 1

    return best_threshold
