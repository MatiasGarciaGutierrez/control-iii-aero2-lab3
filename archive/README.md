# Control III Lab 3 · Dissipativity and passivity

The lab studies a DC motor with aerodynamic drag and a passivity-based position controller for the Quanser AERO 2.

- [Compiled laboratory report](report/lab3_report.pdf)
- [LaTeX source and build instructions](report/README.md)
- [Simulation results and model notes](docs/report.md)
- [Course handout](course/Automatic_Control_III_Computer_Room_III.pdf)

## Run the simulations

Set MATLAB's Current Folder to the repository root, then run:

```matlab
setup_project
part1_q1
part2_aero2
```

The Part I script sweeps sinusoidal voltage inputs and runs the current-feedback experiment. Part II runs the supplied 60-second reference with noisy, quantized measurements for both controllers and the optional damping sweep. It selects the packaged R2021a exports on releases earlier than R2024b. MATLAB, Simulink, and Stateflow are required. The supplied R2025b baseline and initializer are in `course/`. The runnable models are in `simulink/`.

Simulations were verified on R2024b. The R2021a exports were reopened and simulated in R2024b. Native R2021a execution and prototype validation are pending.
