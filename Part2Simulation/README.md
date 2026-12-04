# Part2Simulation

Offline twin of every AERO 2 hardware run of Lab 3, Part II (Exercise 6).
Each run uses the setup of the device (`nlc_setup.m` = lines 1-57 of
`../Part2HardwareRun/nlc_full_hardware_run.m`) plus its own run block copied
verbatim from that file, and simulates `lin_feedback_simplified.slx` as it is.

## Runs

| run | change in the hardware file | hardware record | folder |
|---|---|---|---|
| 0.0 | nothing (recorded reference = 50 % profile) | `run0.0-NothingChanged.fig` | `run0.0/` |
| 1.0 | Kp = Ki = 0, Kd/2, references 0, hand pushes | `run1.0-dampening.fig` | `run1.0-1.1/` |
| 1.1 | Kp = Ki = 0, full Kd, references 0, hand pushes | `run1.1-heavier-dampening.fig` | `run1.0-1.1/` |
| 2.0 | references x 0.2 | `run2.0-20percentU.fig` | `run2.0-2.1/` |
| 2.1 | references x 0.5 | `run2.1-50percentU.fig` | `run2.0-2.1/` |
| 3.0 | Kp = 2.5, Kd = 2 (last lab's gains), full profile | `run3.0.fig` | `run3.0-3.1/` |
| 3.1 | Kp = 2.5, Kd = 2, Ki = 1 (stopped at 19.9 s) | `run3.1-WithKiOn.fig` | `run3.0-3.1/` |
| 4.0 | 0.2 Hz sines, yaw 0.5 / pitch 0.3 rad | `run4.0-sinewavetracking.fig` | `run4.0/` |

Design gains (base file): Kp = 2.5626, Kd = 2.6373, Ki = 0; speed loops 0.8 / 10 / 0.5.

Each folder holds one script per run (`run1_0.m`, ...) and its outputs:

- `runX.Y_sim.png`     simulation alone, scope look (yellow reference, blue simulation)
- `runX.Y_hw.png`      device alone, scope look (yellow reference, blue AERO 2, gray = hand disturbance)
- `runX.Y_compare.png` reference, AERO 2 (blue) and simulation (orange), with legend
- `runX.Y_sim.mat`     t, logdata, gains, references, metrics `R`, `DISTURB`

`DISTURB` at the top of each script lists the hand-disturbance intervals seen in the
hardware record. They are candidates found by eye and must be confirmed.
`run1.0-1.1/drift_analysis.m` estimates the residual pitch torque from the drift between pushes.

## How to run

```matlab
cd Part2Simulation
run_all              % all runs (about 1 min each) + results_summary.csv
run_all('none')      % only rebuild results_summary.csv from the .mat files
run('run2.0-2.1/run2_1.m')   % one run
```

The model is never saved; caches go to a temp folder (no `slprj`, no `.slxc` here).

## Helpers

- `sim_run.m`      simulate with the caller's workspace (optional plant initial state `x0`, or piecewise restarts from a hardware record)
- `read_hw_fig.m`  read the scope print (`[ref, hw]`)
- `scope_plot.m`   two-panel scope-style figure (also used by the 4(c)/5(a) folders)
- `run_metrics.m`  RMS and peak error over the hardware duration, with and without `DISTURB`

## The one wiring difference: simulation vs device

- **Simulation** (`lin_feedback_simplified.slx` here): the Kd term in Subsystem3 (yaw) and
  Subsystem2 (pitch) is `Kd*(d(ref)/dt - dangle)`, where `dangle` is the rate output of the
  simulated plant (quantised and noisy when `meas_on = 1`).
- **Device** (`../Part2HardwareRun/lin_feedback_simplified.slx`): the AERO 2 has encoders only,
  no velocity sensor. The Kd term is `Kd*du/dt` of the measured error `ref - angle`; `dangle`
  is unconnected.

The offline runs are the prediction made with the simulation model as it is, so they keep
the rate-sensor wiring.

Runs 1.0/1.1: the hand pushes cannot be reproduced. The simulation is restarted after each
push (`sim_run('Restart', hw, 'Disturb', DISTURB)`) from the measured angles and rates
(least-squares line over the first 0.15 s after the band) and runs to the next push or the
end of the record; inside the bands it is NaN, so only the `_exdist` metrics compare the two.
