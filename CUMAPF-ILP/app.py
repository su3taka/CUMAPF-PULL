import argparse
import os
from line_profiler import LineProfiler
import time

from ilp import (
    CUMAPF,
    get_grid,
    get_scenario,
    is_valid_mapf_solution,
    save_configs_for_visualizer,
)

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "-m",
        "--map-file",
        type=str,
        default=os.path.join(
            os.path.dirname(__file__), "assets", "random-32-32-20.map"
        ),
    )
    parser.add_argument(
        "-i",
        "--scen-file",
        type=str,
        default=os.path.join(
            os.path.dirname(__file__), "assets", "random-32-32-20-random-1-cu.scen"
        ),
    )
    parser.add_argument(
        "-N",
        "--num-agents",
        type=int,
        default=300,
    )
    parser.add_argument(
        "-o",
        "--output-file",
        type=str,
        default=os.path.join(os.path.dirname(__file__), "output.txt"),
    )
    parser.add_argument("-s", "--seed", type=int, default=0)
    parser.add_argument("--max-timestep", type=int, default=400)
    parser.add_argument(
        "-e",
        "--execution-file",
        type=str,
        default=f"execution-64-64-20-1000-notiebreak",
    )
    args = parser.parse_args()
    result_files = args.execution_file

    # define problem instance
    grid = get_grid(args.map_file)
    starts, goals = get_scenario(args.scen_file, args.num_agents)

    # solve MAPF
    cumapf = CUMAPF(grid, starts, goals, seed=args.seed)
    start = time.time()
    plan = cumapf.run(max_timestep=args.max_timestep)
    end = time.time()
    print(f"solving time: {end - start} sec")

    # validation: True -> feasible solution
    flag = ""
    solved = is_valid_mapf_solution(grid, starts, goals, plan)
    print(f"solved: {solved}")
    if not solved:
        flag = "F"

    # save result
    output_file = args.output_file.replace(".txt", f"{flag}.txt")
    save_configs_for_visualizer(plan, output_file)
    print(f"output file: {output_file}")
    open(result_files, "a").write(f"{solved}, {len(plan)-1}, {end - start}\n")
