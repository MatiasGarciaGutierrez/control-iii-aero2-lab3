# Simulation results

See the [laboratory report](../report/lab3_report.pdf) for the derivations and discussion.

## DC motor

At 0.1 V peak over 40 cycles per frequency, the largest measured current-to-voltage norm ratio was 0.48897 A/V at 10.62 rad/s. Passivity bounds it by 0.5 A/V. With current feedback gain 2 V/A and initial speed 20 rad/s, the shaft stopped at 3.56003 rad.

## AERO 2

The full 60 s runs use the supplied yaw and pitch references, `meas_on = 1`, and measured-angle logs. The PD gains were tuned at level pitch. The voltage-limit column is the fraction of log samples at which at least one channel reached 24 V in magnitude.

| Controller | Yaw RMS (rad) | Pitch RMS (rad) | Yaw peak (rad) | Pitch peak (rad) | Voltage limit |
|---|---:|---:|---:|---:|---:|
| Feedback linearization | 0.008345 | 0.005430 | 0.036771 | 0.020133 | 0% |
| PD + gravity | 0.007736 | 0.005777 | 0.034949 | 0.021227 | 0% |
| PD, 4× damping | 0.005906 | 0.004354 | 0.017551 | 0.010784 | 0% |
| PD, 16× damping | 0.003346 | 0.003471 | 0.010934 | 0.008628 | 7.33% |
| PD, 64× damping | 0.004738 | 0.003740 | 0.016309 | 0.010784 | 99.22% |

![Tracking errors](../report/images/part2_tracking_errors.png)

The R2024b baseline is the course feedback-linearizing model with Dataset logging on both Scopes. The PD model reuses its rotor loops, sensors and torque filter. The outer gain blocks apply the level-pitch PD gains with zero integral action. The model implements gravity compensation and torque allocation in the MATLAB Function block.

Hardware testing and comparisons require professor approval and lab access.
