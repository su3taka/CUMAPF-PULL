# CUMAPF

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](#license)

The code repository for the paper [**Polynomial-time Configuration Generator for Connected Unlabeled Multi-Agent Path Finding (CUMAPF)**](https://arxiv.org/abs/2510.19567), to appear at ICAPS 2026.

## Description

* This repository provides a Python implementation of algorithm PULL for connected unlabeled MAPF, described in the corresponding paper.
* The repository includes:
  * the implementation of algorithm PULL,
  * sample benchmark files in `assets/`, and
  * simple scripts for generating scenario files.

## Demo

![](./assets/CUMAPF_DEMO.gif)

## Additional Implementation

This repository also includes an ILP reduction in `CUMAPF-ILP/`.

The two implementations are provided as separate subprojects.
Please note that the ILP-based implementation has additional dependencies.

See `CUMAPF-ILP/README.md` for details.

## Paper

If you use this code in published work, please cite the corresponding paper.

```bibtex
@misc{CUMAPF:Suzuki26,
  title         = {Polynomial-time Configuration Generator for Connected Unlabeled Multi-Agent Pathfinding},
  author        = {Takahiro Suzuki and Keisuke Okumura},
  year          = {2026},
  url           = {https://arxiv.org/abs/2510.19567},
  archivePrefix = {arXiv},
  primaryClass  = {cs.MA}
}
```

## Repository Structure

```text
.
├── app.py
├── generate_scen.py
├── assets/
│   ├── instance_generator.py
│   ├── random-8-8-0.map
│   ├── random-8-8-0-random-1-cu.scen
│   ├── random-32-32-5.map
│   ├── random-32-32-5-random-1-cu.scen
│   ├── random-32-32-20.map
│   ├── random-32-32-20-random-1-cu.scen
│   ├── random-32-32-20-50.scen
│   ├── random-32-32-20-100.scen
│   └── random-32-32-20-200.scen
├── pypull/
│   ├── __init__.py
│   ├── cumapf_greedy.py
│   ├── dist_table_cumapf.py
│   └── mapf_utils.py
├── CUMAPF-ILP/
│   ├── app.py
│   └── README.md
└── README.md
```

## Requirements

* Python 3.10 or later
* NumPy

## Quick Start

The only external dependency is `numpy`. 
You can test PULL via:

```bash
python app.py
```

Then, the output plan is written to `output.txt`.

## Usage

You can also specify the input files and parameters explicitly.

```bash
python app.py \
  --map-file assets/random-32-32-20.map \
  --scen-file assets/random-32-32-20-random-1-cu.scen \
  --num-agents 100 \
  --seed 0 \
  --max-timestep 400 \
  --output-file output.txt
```

### Command-line Arguments

* `--map-file`, `-m`: path to the grid map file
* `--scen-file`, `-i`: path to the scenario file
* `--num-agents`, `-N`: number of agents loaded from the scenario file
* `--seed`, `-s`: random seed
* `--max-timestep`: maximum number of timesteps
* `--output-file`, `-o`: path to the output file

## Scenario Generation

This repository also includes a simple script for generating `.scen` files.

```bash
python generate_scen.py
```

The default script generates scenario files from:

* `assets/random-32-32-20.map`

for the following numbers of agents: 50, 100, 200

The generated files are written as:

* `assets/random-32-32-20-50.scen`
* `assets/random-32-32-20-100.scen`
* `assets/random-32-32-20-200.scen`

The generator is implemented in `assets/instance_generator.py`.

## Input and Output Format

The implementation uses the [MovingAI Lab format](https://www.movingai.com/benchmarks/mapf.html) for map files, scenario files, and output files.

## Visualization

The output can be visualized with the following tool:

https://justinshetty.com/mapf-visualizer/

## Example Instances

Small example files are included in `assets/`, for example:

* `assets/random-8-8-0.map`
* `assets/random-8-8-0-random-1-cu.scen`

These files are useful for quick manual checks before running larger instances.

## Notes

* The implementation prioritizes correspondence with the paper.
* Input benchmark files should be redistributed only after checking their original license and source.

## License

This software is released under the MIT License.
