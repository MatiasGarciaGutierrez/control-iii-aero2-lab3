# Control III Lab 3 · Dissipativity and passivity

Part I studies a DC motor with aerodynamic drag. Part II designs a passivity-based PD + gravity position controller for the Quanser AERO 2, compares it in simulation with the feedback-linearising controller, and validates it on the device.

- [Report (PDF)](report/lab3_report.pdf) and its [LaTeX source](report/README.md)
- [Assignment](context/Automatic_Control_III_Computer_Room_III.pdf) and [glossary](context/GLOSSARY.md)

## Folders

| Folder | Contents |
|---|---|
| `matlab/Part1/` | Paul’s DC motor models and initializer used for Part I of the report |
| `Part1Simulation/` | `part1_q1.m` (Exercise 1: L2-gain sweep, current feedback, speed map), `part1_q2.m` (Exercise 2: feedback-linearisation check), the motor model `part1_q1_motor.slx` and its R2021a export |
| `Part2Simulation/` | One model for every offline run (`lin_feedback_simplified.slx`), the base workspace `nlc_setup.m`, the plot helpers, one folder per hardware run (`run0.0/` … `run4.0/`) and the Exercise 4(c) and 5(a) studies. See its [README](Part2Simulation/README.md). |
| `Part2HardwareRun/` | Bench initializer and run settings in `nlc_full_hardware_run.m`, device Scope records in `output_figures/`, and an `lin_feedback_simplified.slx` model containing the simulated plant |
| `report/` | `main.tex`, one answer file per subquestion in `sections/`, figures in `images/` |
| `context/` | Assignment, glossary, visual guides |
| `archive/` | Earlier scripts, experiments and images that the report no longer uses |

## Hardware runs

| Run | Change in `nlc_full_hardware_run.m` | Reference |
|---|---|---|
| 0.0 | none | 50 % profile (as recorded) |
| 1.0 | Kp = Ki = 0, Kd / 2 | zero, hand pushes |
| 1.1 | Kp = Ki = 0, Kd | zero, hand pushes |
| 2.0 | none | 20 % profile |
| 2.1 | none | 50 % profile |
| 3.0 | Kp = 2.5, Kd = 2 (last lab's gains) | full profile |
| 3.1 | Kp = 2.5, Kd = 2, Ki = 1 | full profile, stopped at 19.9 s |
| 4.0 | none | 0.2 Hz sine, yaw 0.5 rad, pitch 0.3 rad |

Compared with last lab's model, the device setup changes two things: the τ line of the MATLAB Function block (PD + gravity) and the Kd term, which differentiates the measured error (du/dt) because the AERO 2 has no velocity sensor.

## Run the simulations

The saved models in `matlab/Part1/` use R2025b. Use the motor-parameter section and the relevant experiment section of `part1_simulink_runs.m` to initialize `part1_motor.slx` (gain sweep) or `part1_feedback.slx` (current feedback). For the earlier Part I runs and the offline twins of the device runs, open the relevant script in MATLAB.

```matlab
Part1Simulation/part1_q1.m        % Exercise 1, about 3 minutes
Part1Simulation/part1_q2.m        % Exercise 2
Part2Simulation/run*/run*.m       % offline twin of each hardware run
```
