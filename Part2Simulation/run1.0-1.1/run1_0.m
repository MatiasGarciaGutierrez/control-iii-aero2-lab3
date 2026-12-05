%RUN1_0  Run 1.0 - damping injection alone with Kd/2 (Kp = Ki = 0, references zero).
%  On the device the arm was pushed by hand (bands DISTURB). The simulation restarts after each push
%  from the measured state (angles, and rates from a least-squares line over the next 0.15 s of the
%  record) and runs to the next push or the end of the record; inside the bands it is left out.
here = fileparts(mfilename('fullpath'));  addpath(fileparts(here));
hwfig = fullfile(here, '..', '..', 'Part2HardwareRun', 'output_figures', 'run1.0-dampening.fig');
nlc_setup

% ---- run block, verbatim from Part2HardwareRun/nlc_full_hardware_run.m ----
% % run 1.0
Kp = 0;  Ki = 0;  Kd = 0.5*Kd;              % second run: without the 0.5 (Kd = 2.6373)
U_v.Data(:) = 0;  U_h.Data(:) = 0;          % references stay at zero
% ---------------------------------------------------------------------------

% hand disturbances seen in the hardware record, [t0 t1] in s
DISTURB = [ 9.9 11.0     % pitch stopped at +0.7 rad and sent down; yaw moves at 10.5 s
           37.3 38.0     % pitch jumps up from -1.7 rad, yaw steps
           40.6 41.0     % pitch rate jumps (kink), small yaw step
           42.8 43.3     % pitch reverses at -0.03 rad, yaw dips
           47.6 48.1];   % pitch reverses at -1.4 rad, yaw bump
% CANDIDATES - to be confirmed by the student (pushes = abrupt kinks in pitch with a yaw step at the same time)

[ref, hw] = read_hw_fig(hwfig);
S = sim_run('Restart', hw, 'Disturb', DISTURB);
scope_plot(S.ref, S.sim, 'Disturb', DISTURB, 'File', fullfile(here, 'run1.0_sim.png'));                       % simulation alone
scope_plot(ref, hw, 'Disturb', DISTURB, 'File', fullfile(here, 'run1.0_hw.png'));             % device alone
scope_plot(ref, [hw S.sim], 'Disturb', DISTURB, 'Legend', true, 'File', fullfile(here, 'run1.0_compare.png'), ...
    'Title', 'Run 1.0: damping only (K_p = K_i = 0, K_d = 1.32): AERO 2 vs simulation restarted after each push');
R = run_metrics('1.0', ref, hw, S, DISTURB);
save(fullfile(here, 'run1.0_sim.mat'), '-struct', 'S');
save(fullfile(here, 'run1.0_sim.mat'), 'R', 'DISTURB', '-append');
