%COMPARE_WITH_SIM  Overlay an archived hardware run on the simulation (Ex. 6(b)).
%   Set runFile to a results/hw/<date>_<tag>.mat produced by save_run (or
%   leave it empty to take the newest one), make sure the workspace holds the
%   SAME stage / gains (run nlc_setup_pbc_hw with the same settings), then run
%   this script. It simulates hardware/pbc_sim.slx (course plant + one-line
%   PBC change, sensors with meas_on = 1) and plots both on the same axes.
%   MATLAB R2021a compatible.

runFile = '';
if isempty(runFile)
    L = dir(fullfile(pwd, 'results', 'hw', '*.mat'));
    L = L(~endsWith({L.name}, '_raw.mat'));
    if isempty(L), error('No archived run in results/hw. Run save_run first.'); end
    [~, i] = max([L.datenum]);
    runFile = fullfile(L(i).folder, L(i).name);
end
S = load(runFile); run = S.run;
fprintf('hardware run: %s\n', runFile);
if isfield(run, 'Kp') && exist('Kp', 'var') && (abs(run.Kp - Kp) > 1e-9 || abs(run.Kd - Kd) > 1e-9)
    warning('Workspace gains (Kp=%.4g, Kd=%.4g) differ from the run (Kp=%.4g, Kd=%.4g).', Kp, Kd, run.Kp, run.Kd);
end

out = sim('pbc_sim', 'StopTime', num2str(tmax));
sl = out.pbc_log; if size(sl, 1) < size(sl, 2), sl = sl.'; end
ts = sl(:, 1) - sl(1, 1); ds = sl(:, 2:end);
th = run.t; dh = run.data;

eh = dh(:, [2 4]) - dh(:, [1 3]);  es = ds(:, [2 4]) - ds(:, [1 3]);
fprintf('%-10s %-14s %-14s\n', '', 'hardware', 'simulation');
fprintf('%-10s %6.4f/%6.4f  %6.4f/%6.4f  rad (yaw/pitch)\n', 'RMS e', ...
    sqrt(trapz(th, eh.^2)/(th(end)-th(1))), sqrt(trapz(ts, es.^2)/(ts(end)-ts(1))));
fprintf('%-10s %6.4f/%6.4f  %6.4f/%6.4f  rad\n', 'peak e', max(abs(eh)), max(abs(es)));
fprintf('%-10s %6.2f/%6.2f  %6.2f/%6.2f  V (main/tail)\n', 'peak V', max(abs(dh(:,7:8))), max(abs(ds(:,7:8))));

figure('Name', 'hardware vs simulation', 'Color', 'w', 'Position', [100 60 1000 760]);
rows = {1, 'yaw \psi [rad]'; 3, 'pitch \theta [rad]'};
for k = 1:2
    c = rows{k,1};
    ax(k) = subplot(4,1,k); %#ok<SAGROW>
    plot(th, dh(:,c), 'k--', th, dh(:,c+1), 'b', ts, ds(:,c+1), 'r'); grid on
    ylabel(rows{k,2}); if k == 1, legend('reference', 'hardware', 'simulation', 'Location', 'best'); end
end
ax(3) = subplot(4,1,3); plot(th, eh(:,1), 'b', ts, es(:,1), 'r', th, eh(:,2), 'b:', ts, es(:,2), 'r:'); grid on
ylabel('error [rad]'); legend('yaw hw', 'yaw sim', 'pitch hw', 'pitch sim', 'Location', 'best');
ax(4) = subplot(4,1,4); plot(th, dh(:,7), 'b', ts, ds(:,7), 'r', th, dh(:,8), 'b:', ts, ds(:,8), 'r:'); grid on
ylabel('V [V]'); xlabel('t [s]'); legend('main hw', 'main sim', 'tail hw', 'tail sim', 'Location', 'best');
linkaxes(ax, 'x'); xlim([0 max(th(end), ts(end))]);
[p, n] = fileparts(runFile);
saveas(gcf, fullfile(p, [n '_vs_sim.png']));
fprintf('saved %s\n', fullfile(p, [n '_vs_sim.png']));
clear S L i sl ts ds th dh eh es rows k c ax p n
