import pulp
import numpy as np
import importlib
from scipy.optimize import linear_sum_assignment
from scipy.spatial.distance import cdist
from gurobipy import GRB
import time

try:
    dist_table_cumapf = importlib.import_module("ilp.dist_table_cumapf")
    SetDistTable = dist_table_cumapf.SetDistTable
    DistTable = dist_table_cumapf.DistTable
    DFSTable = dist_table_cumapf.DFSTable
except ModuleNotFoundError as e:
    print(f"Import error: {e}")

from .mapf_utils import (
    Config,
    Configs,
    Coord,
    Grid,
    get_neighbors,
    is_valid_coord,
    get_setneigh,
)
from .bottleneck_matching import bottleneck_matching_via_disttable

__all__ = ["CUMAPF"]


class CUMAPF:
    def __init__(self, grid: Grid, starts: Config, goals: Config, seed: int = 0):
        self.grid = grid
        self.starts = starts
        self.goals = goals
        self.N = len(self.starts)

    def free_cells(self) -> list[Coord]:
        # Find non-zero elements in the grid and filter valid coordinates
        return [
            (y, x)
            for y, x in np.ndindex(self.grid.shape)
            if is_valid_coord(self.grid, (y, x))
        ]

    def makeboundedCUMAPFinstance(self, starts: Config, goals: Config, tau: int):
        V = self.free_cells()
        # Vset = set(V)
        A = len(starts)
        m = pulp.LpProblem("CUMAPF", pulp.LpMinimize)
        m += 0

        # set constants s_v, t_v, e_uv
        s = {v: int(v in starts) for v in V}
        t = {v: int(v in goals) for v in V}
        nbr = {u: get_neighbors(self.grid, u) + [u] for u in V}

        # define variables

        # x_vt: agent v at time t
        x = pulp.LpVariable.dicts(
            "x", ((v, time) for v in V for time in range(tau + 1)), 0, 1, "Binary"
        )

        # f_uvt: agent moves from u (at time t) to v (at time t+1)
        f = pulp.LpVariable.dicts(
            "f",
            ((u, v, time) for u in V for v in nbr[u] for time in range(tau)),
            0,
            1,
            "Binary",
        )

        # connectivity constraints variables
        # r_vt: root at v at time t
        r = pulp.LpVariable.dicts(
            "r", ((v, time) for v in V for time in range(tau + 1)), 0, 1, "Binary"
        )

        # l_uvt: coin moves towards v from u at time t
        l = pulp.LpVariable.dicts(
            "l",
            ((u, v, time) for u in V for v in nbr[u] for time in range(tau + 1)),
            0,
            A - 1,
            "Integer",
        )

        # valid variable
        for time in range(tau + 1):
            for v in V:
                m += x[(v, time)] <= 1

        # initial, target configuration
        for v in V:
            m += x[(v, 0)] == s[v]
            m += x[(v, tau)] == t[v]

        # outflow constraints
        for time in range(tau):
            for u in V:
                m += pulp.lpSum(f[(u, v, time)] for v in nbr[u]) == x[(u, time)]

        # inflow constraints
        for time in range(tau):
            for u in V:
                m += pulp.lpSum(f[(v, u, time)] for v in nbr[u]) == x[(u, time + 1)]

        # connectivity constraints
        # valid variable
        for time in range(tau + 1):
            for v in V:
                m += r[(v, time)] <= x[(v, time)]

        # select root
        for time in range(tau + 1):
            m += pulp.lpSum(r[(v, time)] for v in V) == 1

        # coin movements
        for time in range(tau + 1):
            for v in V:
                m += (
                    pulp.lpSum(l[(u, v, time)] for u in nbr[v])
                    - pulp.lpSum(l[(v, w, time)] for w in nbr[v])
                    == x[(v, time)] - (A) * r[(v, time)]
                )

        # flow capaity
        for time in range(tau + 1):
            for u in V:
                for v in nbr[u]:
                    m += l[(u, v, time)] <= (A - 1) * x[(u, time)]
        for time in range(tau + 1):
            for v in V:
                for u in nbr[v]:
                    m += l[(u, v, time)] <= (A - 1) * x[(v, time)]

        return m, x

    def run(self, max_timestep: int) -> Configs:
        grid = self.grid
        starts = self.starts
        goals = self.goals
        opt = None

        # solve bottleneck matching
        lb = bottleneck_matching_via_disttable(grid, starts, goals)
        print(f"bottleneck matching distance: {lb}")

        start_time = time.time()

        for step in range(lb, max_timestep + 1):
            # make ILP model
            ilp_model, xvars = self.makeboundedCUMAPFinstance(starts, goals, step)

            # solve ILP
            solver = pulp.GUROBI(
                msg=True,
                timelimit=300,
                MIPFocus=1,
                SolutionLimit=1,
            )
            ilp_model.solve(solver)

            m = ilp_model.solverModel  # gurobipy.Model
            status = m.Status
            feasible = m.SolCount > 0

            if feasible and status in (
                GRB.OPTIMAL,
                GRB.SUBOPTIMAL,
                GRB.INTERRUPTED,
                GRB.TIME_LIMIT,
                GRB.SOLUTION_LIMIT,
            ):
                opt = step
                print(f"Feasible at timestep {step}")
                break

            print(f"No feasible solution at timestep {step}")
            end_time = time.time()
            if end_time - start_time > 300:
                print("Time limit exceeded for ILP solving.")
                break

        if opt is None:
            print("Feasible solution not found up to max_timestep")
            return [self.starts]

        # extract plan from ILP solution
        plan: Configs = []
        for step in range(opt + 1):

            config = {
                v
                for (v, tt), var in xvars.items()
                if tt == step and pulp.value(var) is not None and pulp.value(var) >= 0.5
            }

            plan.append(sorted(list(config)))

        plan_perm = self.backtrack(plan)

        return plan_perm

    @staticmethod
    def backtrack(plan: Configs) -> Configs:
        solution_permuted = [plan[0]]  # starts

        for t in range(1, len(plan)):
            Q_from = np.asarray(solution_permuted[t - 1], dtype=int)
            Q_to = np.asarray(plan[t], dtype=int)
            D = cdist(Q_from, Q_to, metric="cityblock")
            D = np.where(D <= 1, D, np.inf)
            _, perm = linear_sum_assignment(D)
            Q_to_perm = [(int(Q_to[i][0]), int(Q_to[i][1])) for i in perm]
            # print(f"Q_from: {Q_from.positions}, Q_to: {Q_to.positions}, perm: {perm}, D: {D}, Q_to_perm: {Q_to_perm}")
            solution_permuted.append(Q_to_perm)
        return solution_permuted
