# MATLAB Code

This folder contains the MATLAB scripts used for the MRAC simulations.

## Direct MRAC

- `direct/Ideal_Controller_Design_MRAC.m`: computes ideal controller quantities for the linearized plant.
- `direct/Direct_MRAC_3DOF_Linear_Manual_MIMO_Linearized.m`: simulates the direct MIMO MRAC controller with ASPR-filtered tracking error.

## Partial Indirect MRAC

- `indirect/Partial_Indirect_MRAC_3DOF.m`: simulates partial indirect adaptive torque compensation on the nonlinear manipulator.
- `indirect/PD_3DOF_Simulation.m`: baseline PD simulation for comparison.

Run scripts from the repository root so paths remain easy to manage.

The scripts are intentionally kept as readable research scripts rather than packaged functions. Comments are light and focus on the model, controller, adaptation law, and plotting sections.
