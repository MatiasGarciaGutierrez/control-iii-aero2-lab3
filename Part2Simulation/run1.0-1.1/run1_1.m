%RUN1_1  Run 1.1 - damping injection alone with the full Kd (Kp = Ki = 0, references zero).
%  On the device the arm was pushed by hand (bands DISTURB). The simulation restarts after each push
%  from the measured state (angles, and rates from a least-squares line over the next 0.15 s of the
%  record) and runs to the next push or the end of the record; inside the bands it is left out.
here = fileparts(mfilename('fullpath'));  addpath(fileparts(here));
hwfig = fullfile(here, '..', '..', 'Part2HardwareRun', 'output_figures', 'run1.1-heavier-dampening.fig');
nlc_setup

% ---- run block, verbatim from Part2HardwareRun/nlc_full_hardware_run.m ----
% % run 1.1
Kp = 0;  Ki = 0;              % second run: without the 0.5 (Kd = 2.6373)
U_v.Data(:) = 0;  U_h.Data(:) = 0;          % references stay at zero
% ---------------------------------------------------------------------------

% hand disturbances seen in the hardware record, [t0 t1] in s
DISTURB = [ 7.8  8.1     % pitch starts falling, yaw bump
            9.3  9.7     % pitch rate kink, yaw bump
           16.3 16.7     % pitch reverses at -1.53 rad, yaw step
           21.6 22.0     % pitch starts falling from -0.84 rad, yaw dip
           23.4 23.8     % pitch reverses at -1.47 rad, yaw step
           26.7 27.1     % pitch jumps up from -1.02 rad, yaw step
           43.8 44.3     % pitch drops from -0.39 rad, yaw dips
           47.4 47.9];   % pitch reverses at -1.41 rad, yaw step
% CANDIDATES - to be confirmed by the student (pushes = abrupt kinks in pitch with a yaw step at the same time)

[ref, hw] = read_hw_fig(hwfig);
S = sim_run('Restart', hw, 'Disturb', DISTURB);
scope_plot(S.ref, S.sim, 'Disturb', DISTURB, 'File', fullfile(here, 'run1.1_sim.png'));                       % simulation alone
scope_plot(ref, hw, 'Disturb', DISTURB, 'File', fullfile(here, 'run1.1_hw.png'));             % device alone
scope_plot(ref, [hw S.sim], 'Disturb', DISTURB, 'Legend', true, 'File', fullfile(here, 'run1.1_compare.png'), ...
    'Title', 'Run 1.1: damping only (K_p = K_i = 0, K_d = 2.64): AERO 2 vs simulation restarted after each push');
R = run_metrics('1.1', ref, hw, S, DISTURB);
save(fullfile(here, 'run1.1_sim.mat'), '-struct', 'S');
save(fullfile(here, 'run1.1_sim.mat'), 'R', 'DISTURB', '-append');
