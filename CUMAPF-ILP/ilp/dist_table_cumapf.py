from collections import deque
from dataclasses import dataclass, field

import numpy as np

from .mapf_utils import Coord, Grid, Config, get_neighbors, is_valid_coord

__all__ = ["SetDistTable", "DistTable"]


class DistTable:
    grid: np.ndarray  # Set of traversable cells
    goal: tuple[int, int] = None
    Q: deque = field(init=False, default_factory=deque)
    table: np.ndarray = field(init=False)
    parent: dict = field(init=False, default_factory=dict)
    cc: set = field(init=False, default_factory=set)

    def __post_init__(self):
        # Initialize only the table shape here; contents are set in reset()
        self.table = np.full(self.grid.shape, self.grid.size, dtype=int)

    def reset(self, goal: Coord):
        """Initialize the state before running BFS."""
        self.goal = goal
        self.Q.clear()
        self.Q.append(goal)
        self.table.fill(self.grid.size)
        self.table[goal] = 0
        self.parent.clear()
        self.parent[goal] = None
        self.cc.clear()

    def run_bfs(self, U: set[Coord]):
        """Run BFS starting from the current goal."""
        while self.Q:
            u = self.Q.popleft()
            d = self.table[u]
            self.cc.add(u)
            for v in set(get_neighbors(self.grid, u)) & U:
                if d + 1 < self.table[v]:
                    self.cc.add(v)
                    self.table[v] = d + 1
                    self.Q.append(v)
                    self.parent[v] = u

    def get(self, target: Coord) -> int:
        if not is_valid_coord(self.grid, target):
            return self.grid.size
        return self.table[target]

    def get_cc(self) -> set:
        return self.cc

    # @profile
    def get_allcc(self, U: set[Coord]) -> list[set]:
        visited = set()
        all_cc = []

        for u in U:
            if u in visited:
                continue
            self.reset(u)
            self.run_bfs(U)
            cc = self.get_cc()
            all_cc.append(cc)
            visited.update(cc)

        return all_cc

    def has_child(self, target: Coord) -> bool:
        for u in get_neighbors(self.grid, target):
            if self.parent.get(u) == target:
                return True
        return False

    def get_parent(self, target: Coord) -> list[Coord] | None:
        C = set(get_neighbors(self.grid, target))
        D = [c for c in C if self.get(c) == self.get(target) - 1]

        if not D:
            return None
        return D
        # return self.parent.get(target, None)

    def get_path(self, target: Coord) -> list[Coord]:
        if target not in self.parent:
            return []
        path = []
        current = target
        while current is not None:
            path.append(current)
            current = self.parent.get(current)
        return path


class SetDistTable:
    parent: dict = field(init=False, default_factory=dict)

    def __init__(self, grid: Grid, goals: Config):

        self.grid = grid
        self.goals = goals
        self.Q = deque(goals)  # Queue used for BFS
        self.table = np.full(grid.shape, grid.size, dtype=int)
        self.parent = dict()  # Dictionary that records parent nodes

        for goal in goals:
            if is_valid_coord(self.grid, goal):
                self.table[goal] = 0
                self.parent[goal] = None

        # Update the distance table with BFS
        while self.Q:
            u = self.Q.popleft()
            d = self.table[u]
            for v in get_neighbors(self.grid, u):
                if d + 1 < self.table[v]:
                    self.table[v] = d + 1
                    self.Q.append(v)
                    self.parent[v] = u  # Record the parent

    def get(self, start: Coord) -> int:

        if not is_valid_coord(self.grid, start):
            return self.grid.size  # Return the maximum value for invalid coordinates

        return self.table[start]  # Return the precomputed distance

    def get_parent(self, target: Coord) -> list[Coord]:
        return self.parent.get(target, None)

    def get_path(self, target: Coord) -> list[Coord]:
        if target not in self.parent:
            return []
        path = []
        current = target
        while current is not None:
            path.append(current)
            current = self.parent.get(current)
        return path


class DFSTable:
    def __init__(self, grid: Grid, U: set[Coord], start: Coord):
        self.grid = grid
        self.U = U
        self.num = np.full(grid.shape, grid.size, dtype=int)
        self.low = np.full(grid.shape, grid.size, dtype=int)  # Initialization
        self.son = {u: [] for u in U}
        self.tps = []
        self.start = start

        # Start DFS here
        t = 0
        stack = [(None, start)]

        while stack:
            parent, u = stack.pop()
            if self.num[u] != grid.size:
                if self.num[parent] < self.num[u]:
                    continue
                self.low[parent] = min(self.low[parent], self.num[u])
                continue

            if parent is not None:
                self.son[parent].append(u)
            self.tps.append(u)
            self.num[u] = self.low[u] = t
            t += 1
            for v in set(get_neighbors(grid, u)) & U:
                if v == parent:
                    continue
                stack.append((u, v))

        for u in reversed(self.tps):
            for v in self.son[u]:
                self.low[u] = min(self.low[u], self.low[v])

    def get_cutset(self) -> set[Coord]:
        if not is_valid_coord(self.grid, self.start) or (self.start not in self.U):
            return set()
        cutset = set()
        if len(self.son[self.start]) >= 2:  # Degree of the root
            cutset.add(self.start)

        for u in self.U:
            for v in self.son[
                u
            ]:  # For non-root nodes, u is an articulation point iff there exists v in son[u] with low[v] >= num[u]
                if self.low[v] >= self.num[u]:
                    cutset.add(u)
                    break
        return cutset
