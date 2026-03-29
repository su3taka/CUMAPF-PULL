# CUMAPF-ILP

This directory contains an ILP reduction of **CUMAPF**.

Unlike the main implementation in the root repository, this version requires additional dependencies.

## Requirements

* NumPy
* PuLP
* NetworkX
* SciPy
* Gurobi (`gurobipy`)

Please make sure that Gurobi is properly installed and licensed in your environment.

## Usage

```bash
pip install numpy pulp networkx scipy gurobipy
python app.py
```

You can also specify the input files and parameters explicitly.

```bash
python app.py \
  --map-file assets/random-32-32-10.map \
  --scen-file assets/random-32-32-10-random-11-cu.scen \
  --num-agents 300 \
  --seed 0 \
  --max-timestep 400 \
  --output-file output.txt
```

## Input and Output Format

The implementation uses the MovingAI Lab format for map files, scenario files, and output files.

## Visualization

The output can be visualized with the following tool:

https://justinshetty.com/mapf-visualizer/
