# Lab 3 · Passivity-based control of the AERO 2

Terms for Part II of Lab 3: the two position controllers for the Quanser AERO 2 and the hardware session that validates them.

## Models

**Device model**:
The professor's Simulink model on the lab PC that drives the real AERO 2 through QUARC.
_Avoid_: hardware model, QUARC model, the slxc, `lin_feedback_Lars_Matias`

**Simulation model**:
The course's `lin_feedback_simplified.slx` with the simplified twin-rotor plant in place of the device. It is the simulation twin of the device model.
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
One Start-to-Stop on the device with a fixed controller, gains and reference, labelled R0, R1a, R1b, and so on.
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
