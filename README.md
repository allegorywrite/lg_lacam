# LG: Local Guidance for Configuration-Based Multi-Agent Pathfinding

[<img src="https://img.shields.io/badge/arxiv-2509.xxxxx-990000" alt="Arxiv">](https://arxiv.org/abs/2509.xxxxx)

LG is an extension to [LaCAM](https://github.com/kei18/lacam3), introducing local guidance — a mechanism that supplies each agent with spatiotemporal hints during multi-agent pathfinding (MAPF).
While global guidance provides coarse, static information about congestion mitigation, local guidance dynamically constructs agent-wise short-horizon plans to better handle local bottlenecks and congestion in real-time.

<p align="center"> 
<img alt="Concept of Local vs. Global Guidance" src="media/lg-concept.png" width="65%"> 
</p>

LG integrates into the configuration-based MAPF solver LaCAM, maintaining its scalability and completeness while significantly improving solution quality.
Empirical results demonstrate that LG reduces flowtime by up to 38% over baseline LaCAM and outperforms state-of-the-art anytime solvers such as LaCAM3 and LNS2, all while preserving real-time responsiveness for up to 1,000 agents.

<table> 
  <tr> 
    <td>
      <img alt="Lacam" src="media/lacam.gif" width="100%"/>
    </td>
    <td> 
      <img alt="LG Lacam" src="media/lg_lacam.gif" width="100%"/> 
    </td> 
  </tr>
</table>

<!-- <table>
  <tr>
    <td><img alt="10 drones flying amidst obstacles" src="media/10drones.gif" width="100%"/> </td>
    <td>
      <img alt="4 followers chasing a free target" src="media/follower.gif" width="50%"/>
      <br>
      <img alt="10 drones flying around pedestrian" src="media/lf.gif" width="50%"/>
    </td>
  </tr>
</table>

At the moment, LF can trigger its planner at upto 20Hz on a laptop CPU &mdash; this can be   
✔️ **synchronous** (for all agents simultaneously),   
✔️ **asynchronous** (for some agents, "lifelong"),   
✔️ **periodic** (fixed-rate, MPC-like), or   
✔️ **sporadic** (event-triggered, based on goal assignment, tracking performance, new obstacles etc).

We demonstrate all these use-cases, deployed on teams of 5 [Cambridge Robomaster](https://proroklab.github.io/cambridge-robomaster) ground robots and up to 15 [Sanity](https://openreview.net/pdf?id=i5dKOANPZZ) aerial platforms, with 4 dynamic obstacles and up to 10 static obstacles.

> [!NOTE]
> Our implementation does not implicitly define "events" for triggering LF's planner. The API is exposed for such use-cases. -->

## Code
(in review)

## Citation
If you find this work to be useful in your research, please consider citing:

```bibtex
@article{arita2026local,
  title={Local Guidance for Configuration-Based Multi-Agent Pathfinding},
  author={Arita, Tomoki and Okumura, Keisuke},
  journal={Proceedings of the AAAI Conference on Artificial Intelligence},
  year={2026}
}
```