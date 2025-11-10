# LG: Local Guidance for Configuration-Based Multi-Agent Pathfinding

[<img src="https://img.shields.io/badge/arxiv-2510.19072-990000" alt="Arxiv">](https://arxiv.org/abs/2510.19072)

LG is an extension to [LaCAM](https://github.com/kei18/lacam3), introducing local guidance — a mechanism that supplies each agent with spatiotemporal hints during multi-agent pathfinding (MAPF).
While global guidance provides coarse, static information about congestion mitigation, local guidance dynamically constructs agent-wise short-horizon plans to better handle local bottlenecks and congestion in real-time.
The paper will appear at AAAI-26.

<p align="center">
<img alt="Concept of Local vs. Global Guidance" src="media/lg-concept.png" width="65%">
</p>

LG integrates into the configuration-based MAPF solver LaCAM, maintaining its scalability and completeness while significantly improving solution quality.
Empirical results demonstrate that LG reduces flowtime by up to 38% over baseline LaCAM and outperforms state-of-the-art anytime solvers such as LaCAM3 and LNS2, all while preserving real-time responsiveness for up to 1,000 agents.

<table>
  <tr>
    <td align="center">
      <img alt="LaCAM baseline" src="media/lacam.gif" width="96%"/> <p><b>LaCAM</b> — The baseline configuration-based MAPF solver.
      </p>
    </td>
    <td align="center">
      <img alt="LG-LaCAM enhanced" src="media/lg_lacam.gif" width="100%"/> <p><b>LG-LaCAM</b> — LaCAM augmented with <i>local guidance</i>.
      </p>
    </td>
  </tr>
</table>
<p align="center">
  <i>Visualization of 400 agents navigating a multi-room environment.<br> LG-LaCAM visibly alleviates local congestion and accelerates overall flowtime compared to standard LaCAM.</i>
</p>

## Citation
If you find this work to be useful in your research, please consider citing:

```bibtex
@article{arita2025local,
  title={Local Guidance for Configuration-Based Multi-Agent Pathfinding},
  author={Arita, Tomoki and Okumura, Keisuke},
  journal={arXiv preprint arXiv:2510.19072},
  year={2025}
}
```

## Building

All you need is [CMake](https://cmake.org/) (≥v3.16).
The code is written in C++(17).

First, clone this repo with submodules.

```sh
git clone --recursive {this repo}
```

Then, build the project.

```sh
cmake -B build && make -C build -j4
```

## Usage

```sh
build/main -i assets/random-32-32-10-random-1.scen -m assets/random-32-32-10.map -N 400 -v 3 --lg --lg_window 20
```

The result will be saved in `build/result.txt`.

You can find details of all parameters with:

```sh
build/main --help
```

## Visualizer

This repository is compatible with [allegorywrite@mapf-visualizer](https://github.com/allegorywrite/mapf-visualizer).
For example,

```sh
mapf-visualizer assets/random-32-32-10.map build/result.txt
```

## Notes

### install pre-commit for formatting

```sh
pre-commit install
```

### simple test

```sh
ctest --test-dir ./build
```
