%RUN2_0  Run 2.0 - design gains, references at 20 % of the profile (simulation twin).
here = fileparts(mfilename('fullpath'));  addpath(fileparts(here));
hwfig = fullfile(here, '..', '..', 'Part2HardwareRun', 'output_figures', 'run2.0-20percentU.fig');
nlc_setup

% ---- run block, verbatim from Part2HardwareRun/nlc_full_hardware_run.m ----
% run 2.0
U_v.Data = 0.2*U_v.Data;  U_h.Data = 0.2*U_h.Data;   % First run with only 20% input
% ---------------------------------------------------------------------------

% hand disturbances seen in the hardware record, [t0 t1] in s
DISTURB = [14.4 17.0     % pitch drops 0.25 rad in 0.4 s at 14.4 s (yaw error spikes), + recovery
           31.9 34.5];   % pitch drops 0.25 rad at 32.0 s (yaw error spikes), + recovery
% CANDIDATES - to be confirmed by the student (abrupt departures the smooth reference cannot cause)

S = sim_run();
[ref, hw] = read_hw_fig(hwfig);
scope_plot(S.ref, S.sim, 'File', fullfile(here, 'run2.0_sim.png'));                          % simulation alone
scope_plot(ref, hw, 'Disturb', DISTURB, 'File', fullfile(here, 'run2.0_hw.png'));             % device alone
scope_plot(ref, [hw S.sim], 'Disturb', DISTURB, 'Legend', true, 'File', fullfile(here, 'run2.0_compare.png'), ...
    'Title', 'Run 2.0: design gains (K_p = 2.56, K_d = 2.64), 20 % reference - AERO 2 vs simulation');
R = run_metrics('2.0', ref, hw, S, DISTURB);
save(fullfile(here, 'run2.0_sim.mat'), '-struct', 'S');
save(fullfile(here, 'run2.0_sim.mat'), 'R', 'DISTURB', '-append');
