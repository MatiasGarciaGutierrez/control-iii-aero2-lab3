%RUN0_0  Run 0.0 - design gains, unchanged setup (simulation twin).
%  The reference recorded on the device is exactly the 50 % profile (as in run 2.1), so the
%  simulation uses that reference; the assert below checks it against the recording.
here = fileparts(mfilename('fullpath'));  addpath(fileparts(here));
hwfig = fullfile(here, '..', '..', 'Part2HardwareRun', 'output_figures', 'run0.0-NothingChanged.fig');
nlc_setup

% ---- run block, verbatim from Part2HardwareRun/nlc_full_hardware_run.m ----
% run 0.0 - Nothing changes
    % so nothing here (recorded reference: the 50 % profile, as in run 2.1)
% ---------------------------------------------------------------------------

% reference as recorded on the device = 0.5 x the profile of nlc_setup (checked below)
U_v.Data = 0.5*U_v.Data;  U_h.Data = 0.5*U_h.Data;

% hand disturbances seen in the hardware record, [t0 t1] in s
DISTURB = [21.1 24.5     % pitch drops 0.2 rad in 0.3 s at 21.2 s (yaw kinks at the same time), + recovery
           30.7 33.0];   % pitch drops 0.1 rad at 30.8 s (yaw kinks), + recovery
% CANDIDATES - to be confirmed by the student (abrupt departures the smooth reference cannot cause)

S = sim_run();
[ref, hw] = read_hw_fig(hwfig);
scope_plot(S.ref, S.sim, 'File', fullfile(here, 'run0.0_sim.png'));                          % simulation alone
scope_plot(ref, hw, 'Disturb', DISTURB, 'File', fullfile(here, 'run0.0_hw.png'));             % device alone
scope_plot(ref, [hw S.sim], 'Disturb', DISTURB, 'Legend', true, 'File', fullfile(here, 'run0.0_compare.png'), ...
    'Title', 'Run 0.0: design gains (K_p = 2.56, K_d = 2.64), unchanged setup, 50 % reference - AERO 2 vs simulation');
R = run_metrics('0.0', ref, hw, S, DISTURB);
assert(R.ref_diff < 1e-3, 'run 0.0: recorded reference is not 0.5 x the profile');
save(fullfile(here, 'run0.0_sim.mat'), '-struct', 'S');
save(fullfile(here, 'run0.0_sim.mat'), 'R', 'DISTURB', '-append');
