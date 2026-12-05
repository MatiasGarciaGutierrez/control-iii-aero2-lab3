# Lab 3 Part II experiments, one file each

Everything here runs on the two files you use on the lab PC, `lin_feedback_simplified.slx`
and `nlc_setup.m`, with their names unchanged. The Part II edits (block last line, PD gains)
and the rate-filter rewiring are applied **in memory** by `lib/exp_prepare.m`; nothing on
disk changes unless you press Ctrl+S in the model yourself. No new scopes are added.

## Files

| File | Handout | What it does | Runs |
|---|---|---|---|
| `exp1_damping_only.m` | 6(a) stage 1 | Kp = 0, Ki = 0, Kd half then full, references 0, pushes | 2 |
| `exp2_pd_small_steps.m` | 6(a) stage 2 | PD + gravity, profile at 20 % then 50 % | 2 |
| `exp3_full_profile.m` | 6(a) stage 3 | PD + gravity, full profile (the deliverable) | 1 |
| `exp4_kd_x4.m` | optional | Kd x 4 vs Kd x 1 on the 20 % profile | 2 |
| `exp5_fbl_vs_pd.m` | 4(c) | feedback linearisation (files as on disk) vs PD + gravity | 2 |
| `exp6_rate_filter.m` | noise study | encoder noise in the Kd term: lab wiring vs rate filter | 5 |

Helpers in `lib/` (added to the path by every script):

| Function | Role |
|---|---|
| `exp_prepare(name, ...)` | loads the model fresh from disk, applies the edits in memory, returns `S` |
| `exp_run(S, label)` | simulates with the gains and references now in the workspace, returns `R` with metrics |
| `exp_plot(runs, title, ...)` | overlay figure: yaw, pitch, V_main, V_tail (same layout as the two scopes) |
| `exp_save(S, runs, figs)` | writes `results/<name>/<name>_<mode>_<stamp>.mat`, PNGs and a line in `summary.txt` |

## Run it

Simulation (this PC): open a script, press Run. Each one starts with `nlc_setup`, sets its
own gains and references, prepares the model, simulates, plots, saves. Order on the lab day
is exp1, exp2, exp3, then exp4 if there is time. exp5 and exp6 are simulation-only.

Lab PC: set `MODE = 'hw'` at the top of exp1 to exp4 and run the script. It then

1. runs `nlc_setup` and sets the gains and references of that experiment in the workspace;
2. puts the PD line in the MATLAB Function block and, with `RATE = 'lpf2'`, rewires the
   Kd term in Subsystem2 and Subsystem3 to `d(ref)/dt - dangle` (see below);
3. prints what it changed and the checklist: Ctrl+S, Build, Connect, Start, watch the two
   scopes, then `exp_save(S)` to save the logs.

`exp_save(S)` after a hardware run saves `logdata`/`logtime` if the model has the To Workspace
blocks, else the scope logs `Rotor_position_scope` and `Rotor_speed_scope` (switch on "Log data
to workspace" in both scopes if they are not there), plus gains and references.

## The rate filter (exp6)

On the lab PC the Kd term is `du/dt` of the quantised error: the professor's wiring, and what
we had in Lab 2. One encoder count (0.0031 rad pitch, 0.0015 rad yaw) in one sample of 2 ms is a
rate jump of 1.5 rad/s; times Kd = 2.64 that is a 4 N*m torque jump. That is the chatter on the
voltages and the rotors. The simulation model never showed it because its plant block outputs
a rate-sensor signal and its outer loops use `d(ref)/dt - rate`.

The fix uses blocks that already exist in the lab model, in each of Subsystem2 and Subsystem3:

```
old:  Sum2 (ref - angle) --> Derivative --> de (+)      de (-) empty      dangle unused
new:  ref ----------------> Derivative --> de (+)      dangle --> de (-)
```

`dangle` is the second output of the QUARC "Second-Order Low-Pass Filter" block in "System"
(natural frequency 10 rad/s, damping 0.8 by default): the filtered derivative of the encoder
angle, H(s) = wn^2 s / (s^2 + 2 zeta wn s + wn^2). `exp_prepare(..., 'rate', 'lpf2', 'wn', 20)`
does the rewiring and sets wn. In simulation the same filter is inserted at the root of the
model as two Transfer Fcn blocks fed by the quantised angles, so the comparison is fair.

Numbers from `exp6_rate_filter.m` (full profile, meas_on = 1, PD + gravity, errors in rad,
"V chatter" = RMS of the voltage minus its 0.1 s moving average, main / tail):

| Rate used by the Kd term | yaw RMS | pitch RMS | yaw peak | pitch peak | peak V | V chatter |
|---|---|---|---|---|---|---|
| simulation as is: rate sensor of the plant block | 0.0073 | 0.0061 | 0.0334 | 0.0224 | 12.2 V | 1.4 / 1.6 V |
| **lab wiring: du/dt of the quantised error** | **0.0447** | **0.0506** | 0.111 | 0.154 | 24.0 V | **7.0 / 7.0 V** |
| **rewired, QUARC filter 10 rad/s (recommended)** | **0.0023** | **0.0027** | 0.0174 | 0.0143 | 12.3 V | **0.7 / 1.0 V** |
| rewired, filter 20 rad/s | 0.0045 | 0.0041 | 0.0215 | 0.0171 | 16.5 V | 2.1 / 2.5 V |
| rewired, filter 40 rad/s | 0.0063 | 0.0056 | 0.0276 | 0.0199 | 22.1 V | 5.1 / 5.4 V |

The filter at 10 rad/s lags 18 degrees at the closed-loop wn = 1.94 rad/s (damping keeps 95 %
of its strength); faster filters let more noise through for no gain, so the QUARC block stays
at its default. Section 8 of `docs/aero2_hardware_day.html` has the same table and the figure.

## What the simulations say per experiment (defaults: lpf2, 10 rad/s)

| Experiment | Result |
|---|---|
| exp1 | pushes of 0.3 / 0.25 rad/s die out in 1 to 2 s, no oscillation, arm stays where it stopped; travel J*qdot0/Kd: 0.146 / 0.136 rad with Kd/2, 0.086 / 0.083 rad with Kd |
| exp2 | 20 %: peak error 0.0055 / 0.0065 rad, 8.9 V; 50 %: 0.0103 / 0.0073 rad, 11.5 V; no overshoot, no saturation |
| exp3 | full profile: RMS 0.0023 / 0.0027 rad, peak 0.0174 / 0.0143 rad, 12.3 V; pitch error on the sine 0.0047 rad (theory 0.0055) |
| exp4 | Kd x 2 still clean (peak 0.0039 / 0.0045 rad, 16.6 V); **Kd x 4 is a relay oscillation**: +/-24 V square wave at 0.8 Hz, 89 % of the samples at the limit. On the rig: x 2 at most |
| exp5 | FBL 0.0084 / 0.0055 rad RMS, 11.3 V; PD + gravity 0.0073 / 0.0061 rad, 12.2 V (rate 'asis' for both) |

## Results folder

```
results/<experiment>/
  <experiment>_<sim|hw>_<yyyyMMdd_HHmmss>.mat     runs (sim) or logs (hw), plus meta: gains, refs, notes
  <experiment>_<sim|hw>_<yyyyMMdd_HHmmss>_figN.png
  summary.txt                                     one line per run: gains, RMS/peak errors, V chatter, |V| max
```
