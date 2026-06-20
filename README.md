# Robust Position Tracking of a 3-DOF Manipulator Using MRAC

MATLAB implementation accompanying the REEPE 2026 paper **"Robust Position Tracking of a 3-DOF Manipulator Using Model Reference Adaptive Control"**.

This repository provides simulation code for adaptive joint-position tracking of a voltage-driven three-degree-of-freedom robotic manipulator. It includes a direct linearized MIMO MRAC implementation with ASPR-filtered tracking error, a partial indirect nonlinear adaptive torque-compensation controller, and a PD baseline for comparison.

<p align="center">
  <img src="media/figures/Graphical%20Abstract.png" alt="Graphical abstract for direct and indirect MRAC control of a 3-DOF manipulator" width="100%">
</p>

## Manipulator Model

<p align="center">
  <img src="media/figures/3DoF%20Manipulator.png" alt="3-DOF robotic manipulator model" width="55%">
</p>

The plant is a 3-DOF robotic manipulator actuated by DC servomotors. The simulations consider nonlinear coupling, gravity, friction, actuator voltage limits, payload/load variation, and tracking of smooth time-varying joint references.

## Results

<table>
  <tr>
    <td><img src="media/results/Joint%20Position%20Tracking%20Performance.png" alt="Joint position tracking performance"></td>
    <td><img src="media/results/Augmented%20Tracking%20Errors.png" alt="Augmented tracking errors"></td>
  </tr>
  <tr>
    <td><img src="media/results/Evolution%20of%20Adaptive%20Gains.png" alt="Evolution of adaptive gains"></td>
    <td><img src="media/results/Voltage%20Control%20Signals.png" alt="Voltage control signals"></td>
  </tr>
  <tr>
    <td><img src="media/results/Selected%20Adaptive%20Gains%20Compared%20to%20Ideal%20MRAC%20Gains.png" alt="Selected adaptive gains compared to ideal MRAC gains"></td>
    <td><img src="media/results/Partial_Indirect_MRAC_Performance.png" alt="Partial indirect MRAC performance"></td>
  </tr>
</table>

## Citation

If you use this repository in academic work, please cite our paper:

```bibtex
@INPROCEEDINGS{11481442,
  author={Abdullah, Mohamed H. and Emran, Bara J.},
  booktitle={2026 8th International Youth Conference on Radio Electronics, Electrical and Power Engineering (REEPE)},
  title={Robust Position Tracking of a 3-DOF Manipulator Using Model Reference Adaptive Control},
  year={2026},
  volume={},
  number={},
  pages={1-7},
  keywords={Payloads;Military aircraft;Space technology;Filtering;Filters;Circuits and systems;Oscillators;MIMO;Protocols;HTTP;Model Reference Adaptive Control (MRAC);adaptive control;robotic manipulators;ASPR filtering;linearized MIMO systems;trajectory tracking},
  doi={10.1109/REEPE69046.2026.11481442}
}
```

## Repository Contents

```text
code/matlab/direct/Ideal_Controller_Design_MRAC.m                    Ideal matching gain calculation
code/matlab/direct/Direct_MRAC_3DOF_Linear_Manual_MIMO_Linearized.m   Direct MIMO MRAC simulation
code/matlab/indirect/Partial_Indirect_MRAC_3DOF.m                     Nonlinear partial indirect MRAC simulation
code/matlab/indirect/PD_3DOF_Simulation.m                             PD and direct MRAC baseline comparison
media/figures/Graphical Abstract.png                                  Repository graphical abstract
media/figures/3DoF Manipulator.png                                    Manipulator schematic
media/results/                                                        Simulation result figures
```

## Requirements

- MATLAB R2021a or newer recommended
- Standard MATLAB numerical and plotting functions
- No external MATLAB toolboxes are required by the included scripts

## Quick Start

Run the ideal direct-MRAC matching gain calculation:

```matlab
run("code/matlab/direct/Ideal_Controller_Design_MRAC.m")
```

Run the direct MIMO MRAC simulation:

```matlab
run("code/matlab/direct/Direct_MRAC_3DOF_Linear_Manual_MIMO_Linearized.m")
```

Run the nonlinear partial indirect MRAC simulation:

```matlab
run("code/matlab/indirect/Partial_Indirect_MRAC_3DOF.m")
```

Run the PD/MRAC baseline comparison:

```matlab
run("code/matlab/indirect/PD_3DOF_Simulation.m")
```

## Notes

- The direct MRAC script uses a linearized plant model and an ASPR filter to form the augmented tracking error used by the adaptive law.
- The partial indirect MRAC script runs on the nonlinear manipulator model and adapts structured compensation terms for uncertainty in friction, gravity, and load effects.
- The PD/MRAC comparison script includes actuator lag, voltage saturation, measurement noise, payload variation, friction variation, and disturbance torque.
- Result images are committed under `media/results/` so they render directly on GitHub.

## Authors

| Author | Profiles |
| --- | --- |
| Mohamed H. Abdullah | [![ORCID](https://img.shields.io/badge/ORCID-A6CE39?logo=orcid&logoColor=white)](https://orcid.org/0009-0006-9253-5994) [![Google Scholar](https://img.shields.io/badge/Scholar-4285F4?logo=googlescholar&logoColor=white)](https://scholar.google.com/citations?hl=en&user=ynpcFeQAAAAJ&view_op=list_works&sortby=pubdate) |
| Bara J. Emran | [![ORCID](https://img.shields.io/badge/ORCID-A6CE39?logo=orcid&logoColor=white)](https://orcid.org/0000-0002-2927-2689) [![Google Scholar](https://img.shields.io/badge/Scholar-4285F4?logo=googlescholar&logoColor=white)](https://scholar.google.com/citations?user=kMAXFDUAAAAJ&hl=en) |

## License

This project is released under the BSD-3-Clause License. See [LICENSE](LICENSE) for details.
