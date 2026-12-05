%RUN2_1  Run 2.1 - design gains, references at 50 % of the profile (simulation twin).
here = fileparts(mfilename('fullpath'));  addpath(fileparts(here));
hwfig = fullfile(here, '..', '..', 'Part2HardwareRun', 'output_figures', 'run2.1-50percentU.fig');
nlc_setup

% ---- run block, verbatim from Part2HardwareRun/nlc_full_hardware_run.m ----
% run 2.1
U_v.Data = 0.5*U_v.Data;  U_h.Data = 0.5*U_h.Data;   % second run: 0.5 instead of 0.2
% ---------------------------------------------------------------------------

% hand disturbances seen in the hardware record, [t0 t1] in s
DISTURB = [46.6 50.5];   % pitch drops 0.27 rad in 0.4 s at 46.7 s, yaw kinks, + recovery
% CANDIDATES - to be confirmed by the student (abrupt departure the smooth reference cannot cause)

S = sim_run();
[ref, hw] = read_hw_fig(hwfig);
scope_plot(S.ref, S.sim, 'File', fullfile(here, 'run2.1_sim.png'));                          % simulation alone
scope_plot(ref, hw, 'Disturb', DISTURB, 'File', fullfile(here, 'run2.1_hw.png'));             % device alone
scope_plot(ref, [hw S.sim], 'Disturb', DISTURB, 'Legend', true, 'File', fullfile(here, 'run2.1_compare.png'), ...
    'Title', 'Run 2.1: design gains (K_p = 2.56, K_d = 2.64), 50 % reference - AERO 2 vs simulation');
R = run_metrics('2.1', ref, hw, S, DISTURB);
save(fullfile(here, 'run2.1_sim.mat'), '-struct', 'S');
save(fullfile(here, 'run2.1_sim.mat'), 'R', 'DISTURB', '-append');
