import numpy as np

from .dist_table_cumapf import SetDistTable, DistTable, DFSTable
from .mapf_utils import Config, Configs, Coord, Grid, get_neighbors, get_setneigh


class CUMAPF:
    def __init__(self, grid: Grid, starts: Config, goals: Config, seed: int = 0):
        self.grid = grid
        self.starts = starts
        self.goals = goals
        self.N = len(self.starts)

        self.setdist = SetDistTable(self.grid, self.goals)

        # Used for tie-breaking among vertices with the same goal distance.
        top = min(self.starts, key=lambda u: self.setdist.get(u))
        ground = self.setdist.get_path(top)[-1]
        dist_table_g = DistTable(self.grid)
        dist_table_g.reset(ground)
        dist_table_g.run_bfs({u for u in np.ndindex(self.grid.shape)})
        self.dist_table = dist_table_g

        # Occupancy caches for the current and next configurations.
        self.NIL = self.N  # meaning \bot
        self.NIL_COORD: Coord = self.grid.shape  # meaning \bot
        self.occupied_now = np.full(grid.shape, self.NIL, dtype=int)
        self.occupied_nxt = np.full(grid.shape, self.NIL, dtype=int)
        self.random = np.random.default_rng(seed)

    def funcCUMAPF(
        self,
        Q_from: Config,
        Q_to: Config,
        t: Coord,
        R: set[int],
        P: set[Coord],
    ) -> set[int]:
        """Apply the procedure PULL toward target vertex t.

        Parameters follow the notation of the paper as closely as possible:
        - Q_from: current configuration
        - Q_to: next configuration being constructed
        - t: target vertex to be occupied in Q_to
        - R: indices of already reassigned agents
        - P: a protected vertex set that must not be modified in this call
        """

        # Compute F: the reachable occupied vertices from t in G[Q_from[A \ R] \cup {t}].
        BFSTable = DistTable(self.grid)
        BFSTable.reset(t)
        BFSTable.run_bfs({Q_from[i] for i in range(len(Q_from)) if i not in R} | {t})
        F = BFSTable.get_cc()

        # Compute B: cut vertices in G[Q_to(A) \cup {t}].
        DFS = DFSTable(self.grid, set(Q_to) | {t}, t)
        B = DFS.get_cutset()

        # Select a movable vertex in F \ (B \cup P \cup {t}).
        VS = (F - B) - (P | {t})
        if not VS:
            return R

        cur = max(VS, key=lambda u: self.setdist.get(u))

        # Shift agents along a BFS path until t becomes occupied.
        while cur != t:
            i = int(self.occupied_now[cur])
            parents: list[Coord] = BFSTable.get_parent(cur)
            Q_to[i] = max(
                parents,
                key=lambda u: len(
                    {
                        v
                        for v in get_neighbors(self.grid, u)
                        if self.occupied_nxt[v] == self.NIL
                    }
                ),
            )
            R.add(i)
            cur = Q_to[i]
            self.occupied_nxt[cur] = i
        return R

    def step(self, Q_from: Config) -> Config:
        """Construct the next configuration from Q_from."""

        # Setup occupancy tables for the current step.
        Q_to: Config = []
        for i, v in enumerate(Q_from):
            Q_to.append(Q_from[i])
            self.occupied_now[v] = i

        R: set[int] = set()
        T = set(self.goals)
        Q_from_set = set(Q_from)

        # Goal-overlap handling in Algorithm 1.
        if Q_from_set & T:
            # Enumerate connected components of G[Q_from \cap T].
            P = DistTable(self.grid).get_allcc(Q_from_set & T)
            P = sorted(P, key=lambda P_i: len(P_i), reverse=True)

            for P_i in P:
                # Try to occupy goal neighbors of the current component.
                for t in get_setneigh(self.grid, P_i) & T:
                    if self.occupied_nxt[t] == self.NIL:
                        R = self.funcCUMAPF(Q_from, Q_to, t, R, P_i)

                # Lock agents that stay inside the processed goal component.
                for u in P_i:
                    i = self.occupied_now[u]
                    if Q_to[i] == Q_from[i]:
                        R.add(int(i))
                        Q_to[i] = u
                        self.occupied_nxt[u] = i

        # Main operation for agents not yet fixed in goal vertices.
        NQ_from = sorted(
            get_setneigh(self.grid, Q_from_set),
            key=lambda u: self.setdist.get(u) + self.dist_table.get(u) / len(Q_from),
            reverse=False,
        )
        # Tie-breaking uses the distance from the selected ground vertex.

        for u in NQ_from:
            if self.occupied_nxt[u] == self.NIL:
                R = self.funcCUMAPF(Q_from, Q_to, u, R, set())

        # Cleanup occupancy tables.
        for q_from, q_to in zip(Q_from, Q_to):
            self.occupied_now[q_from] = self.NIL
            self.occupied_nxt[q_to] = self.NIL

        return Q_to

    def run(self, max_timestep: int = 1000) -> Configs:
        """Generate a sequence of configurations until all agents reach goal vertices."""

        configs = [self.starts]
        while len(configs) <= max_timestep:
            Q = self.step(configs[-1])
            configs.append(Q)
            print(f"step {len(configs) - 1} finished")

            if all(q in self.goals for q in Q):
                break

        return configs
