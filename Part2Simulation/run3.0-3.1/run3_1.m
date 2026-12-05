%RUN3_1  Run 3.1 - full profile, last lab's gains plus integral action Ki = 1 (simulation twin).
%  The device run was stopped at 19.9 s; 60 s are simulated, the comparison figure and the
%  metrics use the hardware duration only.
here = fileparts(mfilename('fullpath'));  addpath(fileparts(here));
hwfig = fullfile(here, '..', '..', 'Part2HardwareRun', 'output_figures', 'run3.1-WithKiOn.fig');
nlc_setup

% ---- run block, verbatim from Part2HardwareRun/nlc_full_hardware_run.m ----
% run 3.1 - use the old lab values and Ki as well! (tau = the PD + gravity
% line in the MATLAB Function block of the .slx)
Kp=2.5;
Kd=2;
Ki = 1;
% ---------------------------------------------------------------------------

% hand disturbances seen in the hardware record, [t0 t1] in s
DISTURB = [3.66 19.94];  % pitch stops at 0.12 rad and stays within +-1 encoder count (0.1135-0.1197 rad)
                         % to the end while its reference rises to 0.58 rad: arm held or blocked
% CANDIDATES - to be confirmed by the student

S = sim_run();
[ref, hw] = read_hw_fig(hwfig);
k = 1:numel(hw.t)-1;                % last sample (t = 19.944 s) is the stop: the encoders reset to 0
ref.t = ref.t(k);  ref.q = ref.q(k, :);  hw.t = hw.t(k);  hw.q = hw.q(k, :);
scope_plot(S.ref, S.sim, 'File', fullfile(here, 'run3.1_sim.png'));                          % simulation alone
scope_plot(ref, hw, 'Disturb', DISTURB, 'File', fullfile(here, 'run3.1_hw.png'));             % device alone
scope_plot(ref, [hw S.sim], 'Disturb', DISTURB, 'Legend', true, 'XLim', [0 20], 'File', fullfile(here, 'run3.1_compare.png'), ...
    'Title', 'Run 3.1: K_p = 2.5, K_d = 2, K_i = 1, full reference (device stopped at 19.9 s) - AERO 2 vs simulation');
R = run_metrics('3.1', ref, hw, S, DISTURB);
save(fullfile(here, 'run3.1_sim.mat'), '-struct', 'S');
save(fullfile(here, 'run3.1_sim.mat'), 'R', 'DISTURB', '-append');
