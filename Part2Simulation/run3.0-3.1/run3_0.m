%RUN3_0  Run 3.0 - full reference profile with last lab's gains Kp = 2.5, Kd = 2 (simulation twin).
here = fileparts(mfilename('fullpath'));  addpath(fileparts(here));
hwfig = fullfile(here, '..', '..', 'Part2HardwareRun', 'output_figures', 'run3.0.fig');
nlc_setup

% ---- run block, verbatim from Part2HardwareRun/nlc_full_hardware_run.m ----
% run 3.0 - We use the old lab values for Kp and Kd!
Kp=2.5;
Kd=2;
% ---------------------------------------------------------------------------

% hand disturbances seen in the hardware record, [t0 t1] in s
DISTURB = zeros(0, 2);   % none found: the pitch bumps at 25-30 s and 40-44 s start with the yaw
                         % reference steps (yaw-to-pitch coupling), not abruptly
% CANDIDATES - to be confirmed by the student

S = sim_run();
[ref, hw] = read_hw_fig(hwfig);
scope_plot(S.ref, S.sim, 'File', fullfile(here, 'run3.0_sim.png'));                          % simulation alone
scope_plot(ref, hw, 'Disturb', DISTURB, 'File', fullfile(here, 'run3.0_hw.png'));             % device alone
scope_plot(ref, [hw S.sim], 'Disturb', DISTURB, 'Legend', true, 'File', fullfile(here, 'run3.0_compare.png'), ...
    'Title', 'Run 3.0: last lab''s gains (K_p = 2.5, K_d = 2), full reference - AERO 2 vs simulation');
R = run_metrics('3.0', ref, hw, S, DISTURB);
save(fullfile(here, 'run3.0_sim.mat'), '-struct', 'S');
save(fullfile(here, 'run3.0_sim.mat'), 'R', 'DISTURB', '-append');
