import argparse
import os

from pypull import (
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
            os.path.dirname(__file__), "assets", "random-32-32-20-200.scen"
        ),
    )
    parser.add_argument(
        "-N",
        "--num-agents",
        type=int,
        default=1000,
    )
    parser.add_argument(
        "-o",
        "--output-file",
        type=str,
        default=os.path.join(os.path.dirname(__file__), "output.txt"),
    )
    parser.add_argument("-s", "--seed", type=int, default=0)
    parser.add_argument("--max-timestep", type=int, default=400)
    args = parser.parse_args()

    # define problem instance
    grid = get_grid(args.map_file)
    starts, goals = get_scenario(args.scen_file, args.num_agents)

    # solve MAPF
    pibt = CUMAPF(grid, starts, goals, seed=args.seed)
    plan = pibt.run(max_timestep=args.max_timestep)

    # validation: True -> feasible solution
    flag = "" if is_valid_mapf_solution(grid, starts, goals, plan) else "F"
    print(f"solved: {True if flag=='' else False}")

    # save result
    output_file = args.output_file.replace(".txt", f"{flag}.txt")
    save_configs_for_visualizer(plan, output_file)
    print(f"output file: {output_file}")
