%RUN4_0  Run 4.0 - optional faster reference: 0.2 Hz sines (yaw 0.5 rad, pitch 0.3 rad)
%  with a smooth envelope, design gains (simulation twin).
here = fileparts(mfilename('fullpath'));  addpath(fileparts(here));
hwfig = fullfile(here, '..', '..', 'Part2HardwareRun', 'output_figures', 'run4.0-sinewavetracking.fig');
nlc_setup

% ---- run block, verbatim from Part2HardwareRun/nlc_full_hardware_run.m ----
% run 4.0 - Faster reference (Optional exercise)
t = U_v.Time;  env = (1 - (1 + (t-2)/2.5).*exp(-(t-2)/2.5)).*(t >= 2);
U_v = timeseries(0.5*sin(2*pi*0.2*(t-2)).*env, t);
U_h = timeseries(0.3*sin(2*pi*0.2*(t-2)).*env, t);
% ---------------------------------------------------------------------------

% hand disturbances seen in the hardware record, [t0 t1] in s
DISTURB = zeros(0, 2);   % none found (the ~1 Hz oscillation is present from t = 0.5 s, before the
                         % reference starts, and lasts the whole run: not a push)
% CANDIDATES - to be confirmed by the student

S = sim_run();
[ref, hw] = read_hw_fig(hwfig);
scope_plot(S.ref, S.sim, 'File', fullfile(here, 'run4.0_sim.png'));                          % simulation alone
scope_plot(ref, hw, 'Disturb', DISTURB, 'File', fullfile(here, 'run4.0_hw.png'));             % device alone
scope_plot(ref, [hw S.sim], 'Disturb', DISTURB, 'Legend', true, 'File', fullfile(here, 'run4.0_compare.png'), ...
    'Title', 'Run 4.0: design gains, 0.2 Hz sine reference - AERO 2 vs simulation');
R = run_metrics('4.0', ref, hw, S, DISTURB);
save(fullfile(here, 'run4.0_sim.mat'), '-struct', 'S');
save(fullfile(here, 'run4.0_sim.mat'), 'R', 'DISTURB', '-append');
