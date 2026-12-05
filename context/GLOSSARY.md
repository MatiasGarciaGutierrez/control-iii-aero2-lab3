# Lab 3 · Passivity-based control of the AERO 2

Terms for Part II of Lab 3: the two position controllers for the Quanser AERO 2 and the hardware session that validates them.

## Models

**Last lab's model**:
The course's standard setup that the previous lab ran on the AERO 2 (QUARC). Lab 3 changes only two things in it: the τ line of the MATLAB Function block and the du/dt rerouting.
_Avoid_: the professor's model, the standard model

**Device model**:
Last lab's model with the two Lab 3 changes, run on the real AERO 2 through QUARC. Its outer-loop wiring is mirrored in `Part2HardwareRun/lin_feedback_simplified.slx`.
_Avoid_: hardware model, QUARC model, the slxc, `lin_feedback_Lars_Matias`

**du/dt rerouting**:
On the device the Kd term differentiates the measured error, Kd·Δ(ref − angle)/Δt, because the AERO 2 has no velocity sensor; the `dangle` input is unused. The simulation model instead uses Kd·(d(ref)/dt − dangle) with the rate signal of the simulated plant.
_Avoid_: rate filter, rewiring (without saying which way)

**Simulation model**:
`Part2Simulation/lin_feedback_simplified.slx`: the simplified twin-rotor plant in place of the device, with the PD + gravity τ line. Every offline run uses it, with the base workspace `Part2Simulation/nlc_setup.m` (identical to the hardware setup).
_Avoid_: the model (when it is unclear which one), sim twin

## Controllers

**PD + gravity controller**:
The passivity-based law Υ = g(q) − Kp e − Kd ė of Exercise 4, with no integral action and no inertia or Coriolis terms.
_Avoid_: PBC controller, passivity controller, PD controller (without "+ gravity")

**Feedback-linearising controller (FBL)**:
The law that cancels M, c_q and g and closes PID loops on the resulting double integrators. It is the controller of the unmodified course files.
_Avoid_: linear feedback, the old controller

**Damping injection**:
The PD + gravity controller with Kp = 0: gravity compensation plus a damper, with no spring.
_Avoid_: D-only, damping test

## Hardware session

**Run**:
One Start-to-Stop on the device with a fixed controller, gains and reference, numbered run 0.0, 1.0, 1.1, 2.0, 2.1, 3.0, 3.1, 4.0. Its offline twin in `Part2Simulation/` has the same number.
_Avoid_: trial, experiment (for a single run), test

**Run sheet**:
The ordered checklist of runs for the hardware session. Each run lists its setup, what to do and its expected output.
_Avoid_: protocol, run log

**Stage**:
One of the three phases that Exercise 6(a) requires: damping injection, small steps, full profile. A stage consists of one or more runs.
_Avoid_: step (reserved for a change in the reference)

**Expected output**:
For one run, the simulated response together with the realistic deviations the device is likely to add.
_Avoid_: prediction, target

**Gain pair**:
The single (Kp, Kd) used for both axes, a stiffness [N·m/rad] and a damping [N·m·s/rad].
_Avoid_: PID gains (they are accelerations under FBL, torques under PD + gravity)

**Hand disturbance**:
A push or lift applied by hand to the arm during a run. It is marked as a gray band in the run figures.
_Avoid_: perturbation, manual input
