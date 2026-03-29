from collections import deque
from dataclasses import dataclass, field

import numpy as np

from .mapf_utils import Coord, Grid, Config, get_neighbors, is_valid_coord

__all__ = ["SetDistTable", "DistTable", "DFSTable"]


@dataclass
class DistTable:
    """Distance table computed via BFS from a single source."""

    grid: np.ndarray  # Set of traversable cells
    goal: tuple[int, int] = field(init=False)
    Q: deque = field(init=False, default_factory=deque)
    table: np.ndarray = field(init=False)
    parent: dict = field(init=False, default_factory=dict)
    cc: set = field(init=False, default_factory=set)

    def __post_init__(self):
        # Allocate the distance array once and reuse it across BFS runs.
        # The actual source-dependent state is initialized in reset().
        self.table = np.full(self.grid.shape, self.grid.size, dtype=int)
        self.NIL_COORD: Coord = self.grid.shape

    def reset(self, goal: Coord):
        """Initialize state before BFS"""
        self.goal = goal
        self.Q.clear()
        self.Q.append(goal)
        self.table.fill(self.grid.size)
        self.table[goal] = 0
        self.parent.clear()
        self.parent[goal] = None
        self.cc.clear()

    def run_bfs(self, U: set[Coord]):
        """Execute BFS from the current goal"""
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
        """Return the BFS distance to target."""
        if not is_valid_coord(self.grid, target):
            return self.grid.size
        return self.table[target]

    def get_cc(self) -> set:
        """Return the component reached by the latest BFS."""
        return self.cc

    def get_allcc(self, U: set[Coord]) -> list[set]:
        """Enumerate components in the induced subgraph on U."""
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
        # Check whether target appears as a tree parent in the latest BFS.
        for u in get_neighbors(self.grid, target):
            if self.parent.get(u) == target:
                return True
        return False

    def get_parent(self, target: Coord) -> list[Coord]:
        """Return BFS predecessors that are one step closer to the source."""
        C = set(get_neighbors(self.grid, target))
        D = [c for c in C if self.get(c) == self.get(target) - 1]

        if not D:
            return [self.NIL_COORD]
        return D

    def get_path(self, target: Coord) -> list[Coord]:
        """Reconstruct one BFS path from target back to the source."""
        path = []
        current = target
        while current is not None:
            path.append(current)
            current = self.parent.get(current)
        return path


class SetDistTable:
    """Distance table computed via BFS from a set of goal positions."""

    def __init__(self, grid: Grid, goals: Config):
        self.grid = grid
        self.goals = goals
        self.Q = deque(goals)  # Queue for BFS
        self.table = np.full(grid.shape, grid.size, dtype=int)
        self.parent = dict()  # Dictionary to track parents

        for goal in goals:
            if is_valid_coord(self.grid, goal):
                self.table[goal] = 0
                self.parent[goal] = None

        # Update distance table via BFS
        while self.Q:
            u = self.Q.popleft()
            d = self.table[u]
            for v in get_neighbors(self.grid, u):
                if d + 1 < self.table[v]:
                    self.table[v] = d + 1
                    self.Q.append(v)
                    self.parent[v] = u  # Record parent

    def get(self, start: Coord) -> int:
        if not is_valid_coord(self.grid, start):
            return self.grid.size  # Return maximum value for invalid coordinates

        return self.table[start]  # Return pre-computed distance

    def get_parent(self, target: Coord) -> list[Coord]:
        return self.parent.get(target, [])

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
    """DFS table for computing cut vertices."""

    def __init__(self, grid: Grid, U: set[Coord], start: Coord):
        self.grid = grid
        self.NIL_COORD: Coord = self.grid.shape
        self.U = U
        self.num = np.full(grid.shape, grid.size, dtype=int)
        self.low = np.full(grid.shape, grid.size, dtype=int)  # Initialize
        self.son = {u: [] for u in U}
        self.tps = []
        self.start = start

        # Start DFS
        # The root uses NIL_COORD as a sentinel parent.
        t = 0
        stack: list[tuple[Coord, Coord]] = [(self.NIL_COORD, start)]

        while stack:
            parent, u = stack.pop()
            if self.num[u] != grid.size:
                if self.num[parent] < self.num[u]:
                    continue
                self.low[parent] = min(self.low[parent], self.num[u])
                continue

            if parent != self.NIL_COORD:
                self.son[parent].append(u)
            self.tps.append(u)
            self.num[u] = self.low[u] = t
            t += 1
            for v in set(get_neighbors(grid, u)) & U:
                if v == parent:
                    continue
                stack.append((u, v))

        # Propagate low-link values
        for u in reversed(self.tps):
            for v in self.son[u]:
                self.low[u] = min(self.low[u], self.low[v])

    def get_cutset(self) -> set[Coord]:
        if not is_valid_coord(self.grid, self.start) or (self.start not in self.U):
            return set()
        cutset = set()
        if len(self.son[self.start]) >= 2:  # Root degree
            cutset.add(self.start)

        for u in self.U:
            for v in self.son[
                u
            ]:  # Non-root: cut vertex <=> exists v in son[u] s.t. low[v] >= num[u]
                if self.low[v] >= self.num[u]:
                    cutset.add(u)
                    break
        return cutset
