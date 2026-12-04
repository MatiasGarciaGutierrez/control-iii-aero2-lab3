%SAVE_RUN  Archive, analyse and plot the data of the last run (hardware or sim).
%   Run it right after every experiment, before the next run overwrites the
%   log. It looks for the data in this order:
%     1. pbc_log_h.mat in the Current Folder (written by the QUARC "To Host
%        File" block; variable pbc_log),
%     2. a variable pbc_log in the workspace (simulation "To Workspace" block),
%   archives a copy as  results/hw/<date>_<log_tag>.mat  together with the
%   gains of nlc_setup_pbc_hw.m, prints RMS / peak errors and voltage-limit
%   statistics, and saves a figure next to it.
%   Columns of the log: [t psi_ref psi theta_ref theta w_main w_tail V1 V2]
%   (the same order as logdata of the course simulation model, plus time).
%   MATLAB R2021a compatible.

if ~exist('log_tag', 'var'), log_tag = 'run'; end
if ~exist('notes', 'var'),   notes = '';     end

%% 1. find the data
logFile = fullfile(pwd, 'pbc_log_h.mat');
if exist(logFile, 'file')
    S = load(logFile);
    fn = fieldnames(S);
    raw = S.(fn{1});
    source = logFile;
    info = dir(logFile);
    fprintf('loaded %s (variable %s, written %s)\n', logFile, fn{1}, datestr(info.datenum));
elseif exist('pbc_log', 'var')
    raw = pbc_log;
    source = 'workspace variable pbc_log';
else
    error('No pbc_log_h.mat in %s and no pbc_log in the workspace.', pwd);
end
if size(raw, 1) > size(raw, 2), raw = raw.'; end      % rows = signals
% drop a time row that the block itself may prepend (constant step)
isTime = @(r) numel(r) > 2 && all(abs(diff(r) - (r(2)-r(1))) < 1e-9) && r(2) > r(1);
while size(raw, 1) > 9 && isTime(raw(1, :)), raw(1, :) = []; end
if size(raw, 1) ~= 9
    error('Expected 9 rows [t psi_ref psi theta_ref theta w_main w_tail V1 V2], found %d.', size(raw, 1));
end
t = raw(1, :)';  d = raw(2:end, :)';
t = t - t(1);

%% 2. archive
outDir = fullfile(pwd, 'results', 'hw');
if ~exist(outDir, 'dir'), mkdir(outDir); end
stamp = datestr(now, 'yyyymmdd_HHMMSS');
base = fullfile(outDir, [stamp '_' log_tag]);
run = struct('t', t, 'data', d, 'columns', {{'psi_ref','psi','theta_ref','theta','w_main','w_tail','V1','V2'}}, ...
             'source', source, 'notes', notes, 'log_tag', log_tag);
for v = {'stage','Kp','Kd','Ki','Kd_scale','kp_PI_motor','ki_PI_motor','kw_PI_motor','motor_gains','step_amp','step_Tr','Ts'}
    if exist(v{1}, 'var'), run.(v{1}) = eval(v{1}); end
end
save([base '.mat'], 'run');
if exist(logFile, 'file'), copyfile(logFile, [base '_raw.mat']); end

%% 3. metrics
e = d(:, [2 4]) - d(:, [1 3]);                       % measured - reference
T = t(end) - t(1);
rmsE = sqrt(trapz(t, e.^2) / T);
pkE  = max(abs(e));
satPct = 100 * mean(any(abs(d(:, 7:8)) >= 24 - 1e-6, 2));
Vpk = max(abs(d(:, 7:8)));
fprintf('\n%-8s %-12s %-12s\n', '', 'yaw', 'pitch');
fprintf('%-8s %-12.5f %-12.5f rad\n', 'RMS e', rmsE);
fprintf('%-8s %-12.5f %-12.5f rad\n', 'peak e', pkE);
fprintf('%-8s %-12.5f %-12.5f rad (last 1 s)\n', 'final e', mean(e(t > t(end)-1, :)));
fprintf('%-8s %-12.2f %-12.2f V  (main, tail);  %.2f %% of samples at +/-24 V\n', 'peak V', Vpk, satPct);
fprintf('saved %s.mat\n', base);

%% 4. figure
fig = figure('Name', log_tag, 'Color', 'w', 'Position', [80 80 1000 720]);
ax1 = subplot(4,1,1); plot(t, d(:,1), 'k--', t, d(:,2), 'b'); grid on
ylabel('yaw \psi [rad]'); legend('ref', 'meas', 'Location', 'best');
title(strrep(log_tag, '_', ' '), 'Interpreter', 'none');
ax2 = subplot(4,1,2); plot(t, d(:,3), 'k--', t, d(:,4), 'r'); grid on
ylabel('pitch \theta [rad]');
ax3 = subplot(4,1,3); plot(t, e(:,1), 'b', t, e(:,2), 'r'); grid on
ylabel('error [rad]'); legend('yaw', 'pitch', 'Location', 'best');
ax4 = subplot(4,1,4); plot(t, d(:,7), 'b', t, d(:,8), 'r', t([1 end]), [24 24; -24 -24], 'k:'); grid on
ylabel('V [V]'); xlabel('t [s]'); legend('main', 'tail', 'Location', 'best');
linkaxes([ax1 ax2 ax3 ax4], 'x'); xlim([t(1) t(end)]);
saveas(fig, [base '.png']);
fprintf('saved %s.png\n\n', base);
clear S fn raw isTime source stamp base outDir v T fig ax1 ax2 ax3 ax4 logFile info
