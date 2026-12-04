function T = run_all(only)
%RUN_ALL  Run every run script (simulation twin of each hardware run) and write
%   results_summary.csv (one row per run) from the saved runX.Y_sim.mat files.
%
%   T = run_all            % all runs, then the summary
%   T = run_all('none')    % only rebuild the summary from the saved .mat files

here = fileparts(mfilename('fullpath'));
scripts = {'run0.0/run0_0.m', 'run1.0-1.1/run1_0.m', 'run1.0-1.1/run1_1.m', ...
           'run2.0-2.1/run2_0.m', 'run2.0-2.1/run2_1.m', 'run3.0-3.1/run3_0.m', ...
           'run3.0-3.1/run3_1.m', 'run4.0/run4_0.m'};
if nargin < 1 || ~strcmp(only, 'none')
    for k = 1:numel(scripts)
        runOne(fullfile(here, scripts{k}));
        close all;
    end
end

rows = {};
for k = 1:numel(scripts)
    [d, n] = fileparts(scripts{k});
    id = strrep(n(4:end), '_', '.');
    L = load(fullfile(here, d, ['run' id '_sim.mat']), 'R');
    R = L.R;
    rows(end+1, :) = {['run' id], R.gains.Kp, R.gains.Kd, R.gains.Ki, R.T, R.n_disturb, ...
        R.hw_rms(1), R.hw_rms(2), R.hw_peak(1), R.hw_peak(2), ...
        R.sim_rms(1), R.sim_rms(2), R.sim_peak(1), R.sim_peak(2), ...
        R.hw_rms_ex(1), R.hw_rms_ex(2), R.hw_peak_ex(1), R.hw_peak_ex(2), ...
        R.sim_rms_ex(1), R.sim_rms_ex(2), R.sim_peak_ex(1), R.sim_peak_ex(2), ...
        R.sim_maxV, R.sim_pct_sat}; %#ok<AGROW>
end
T = cell2table(rows, 'VariableNames', {'run', 'Kp', 'Kd', 'Ki', 'T_window_s', 'n_disturb', ...
    'hw_rms_yaw', 'hw_rms_pitch', 'hw_peak_yaw', 'hw_peak_pitch', ...
    'sim_rms_yaw', 'sim_rms_pitch', 'sim_peak_yaw', 'sim_peak_pitch', ...
    'hw_rms_yaw_exdist', 'hw_rms_pitch_exdist', 'hw_peak_yaw_exdist', 'hw_peak_pitch_exdist', ...
    'sim_rms_yaw_exdist', 'sim_rms_pitch_exdist', 'sim_peak_yaw_exdist', 'sim_peak_pitch_exdist', ...
    'sim_maxV', 'sim_pct_at_24V'});
writetable(T, fullfile(here, 'results_summary.csv'));
disp(T);
end

function runOne(file)
% each script in its own workspace
run(file);
end
