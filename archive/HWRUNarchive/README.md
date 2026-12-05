# Hardware session: passivity-based controller on the AERO 2

Files for Part II, Exercise 6 (experimental validation) of Lab 3. The real-device model is the Lab 2 QUARC model `lin_feedback_Lars_Matias.slx`; the controller change is one line in its `MATLAB Function` block, the gains come from the workspace, and a logging block is added so the runs come home as data. The full guide (diagram, protocol, debugging, 6(b) material) is the "AERO 2 Hardware Day" page published from this session.

## Files

| File | Purpose |
| --- | --- |
| `nlc_setup_pbc_hw.m` | Workspace for the real-device model. Edit the `stage` block only: 1 damping only, 2 small steps, 3 full profile, 4 FBL baseline gains (original block). Sets `Ts`, `tmax`, `Kp`, `Kd`, `Ki = 0`, speed-loop gains, `U_v`, `U_h`, prints the expected ω<sub>n</sub>/ζ. R2021a compatible. |
| `pbc_matlab_function.m` | The new body of the `MATLAB Function` block. Minimal edit: replace the last line `tau=Gamma_inv*(M*v+C+D+Grav);` by `tau=Gamma_inv*(v+Grav);`. |
| `apply_pbc_edits.m` | `apply_pbc_edits(src, dst)` copies the model, makes the one-line change, adds the 9-signal `Log signals` Mux and a QUARC `To Host File` (or a `To Workspace` placeholder when QUARC is absent), saves `dst` and an R2021a export. |
| `save_run.m` | Run after every experiment. Reads `pbc_log_h.mat` (To Host File) or the workspace `pbc_log`, archives it under `results/hw/<date>_<log_tag>.mat` with the gains, prints RMS/peak errors and voltage statistics, saves a figure. |
| `compare_with_sim.m` | Overlays an archived run on `pbc_sim.slx` simulated with the same workspace (Exercise 6(b)). |
| `pbc_sim.slx`, `pbc_sim_R2021a.slx` | Course simulation model with the one-line change and a `To Workspace` log, built by `apply_pbc_edits`; outer loops read `Kp`, `Kd`, `Ki` from the workspace. |
| `pbc_hardware.slx`, `pbc_hardware_R2021a.slx` | Fallback: the Lab 2 QUARC model with the one-line change and the log Mux, built without QUARC. Its `To Workspace log` must be replaced by a `To Host File` on the lab PC. Not built or run on the device. |
| `lin_feedback_Lars_Matias_R2021a.slx` | Unmodified Lab 2 hardware model exported for R2021a (the GitHub copy is saved in R2021b and does not open on the lab PCs). |

Log columns: `[t psi_ref psi theta_ref theta w_main w_tail V1 V2]`, the order of `logdata` in the course model plus time.

## On the lab PC

```matlab
addpath('hardware')
nlc_setup_pbc_hw                                   % stage = 1 first
apply_pbc_edits('lin_feedback_Lars_Matias.slx','pbc_hardware.slx')   % or edit by hand
% open pbc_hardware.slx, check the MATLAB Function line and the To Host File fields,
% QUARC: Build, Connect, Start. After the run:
notes = 'what happened';
save_run
```

Stages, each after the professor's approval: (1) `stage = 1`, `Kd_scale` 0.25 → 0.5 → 1, push the arm by hand, it must resist; (2) `stage = 2`, 0.1 then 0.2 rad smooth steps; (3) `stage = 3`, the 60 s profile; optional `Kd_scale = 4` and the FBL comparison with the original model and `stage = 4`.

## Checks done here (R2025b, no QUARC)

`apply_pbc_edits` on the course model and 60 s simulation with `meas_on = 1`: PD + gravity with the single gain pair gives yaw/pitch RMS 0.00734 / 0.00615 rad, peaks 0.0334 / 0.0224 rad, 12 V peak, no saturation; the feedback-linearising baseline gives 0.00841 / 0.00547 rad. Stage 2 (0.1 rad, `step_Tr = 1`) gives peak errors 0.015 / 0.016 rad and 12 V peaks. Outputs are in `results/sim_check/`. The hardware variant was exported to R2021a but cannot be built without QUARC.
