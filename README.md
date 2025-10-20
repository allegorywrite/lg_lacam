# LG: Local Guidance for Configuration-Based Multi-Agent Pathfinding

[<img src="https://img.shields.io/badge/arxiv-2509.xxxxx-990000" alt="Arxiv">](https://arxiv.org/abs/2509.xxxxx)

LG is an extension to [LaCAM](https://github.com/kei18/lacam3), introducing local guidance — a mechanism that supplies each agent with spatiotemporal hints during multi-agent pathfinding (MAPF).
While global guidance provides coarse, static information about congestion mitigation, local guidance dynamically constructs agent-wise short-horizon plans to better handle local bottlenecks and congestion in real-time.

<p align="center"> 
<img alt="Concept of Local vs. Global Guidance" src="media/lg-concept.png" width="65%"> 
</p>

LG integrates into the configuration-based MAPF solver LaCAM, maintaining its scalability and completeness while significantly improving solution quality.
Empirical results demonstrate that LG reduces flowtime by up to 38% over baseline LaCAM and outperforms state-of-the-art anytime solvers such as LaCAM3 and LNS2, all while preserving real-time responsiveness for up to 1,000 agents.

<!-- <table> 
  <tr> 
    <td>
      <img alt="Lacam" src="media/lacam.gif" width="100%"/>
    </td>
    <td> 
      <img alt="LG Lacam" src="media/lg_lacam.gif" width="100%"/> 
    </td> 
  </tr>
</table> -->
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