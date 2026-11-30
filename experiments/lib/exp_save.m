function base = exp_save(S, runs, figs)
%EXP_SAVE  Save one experiment under experiments/results/<name>/ and append one line per
%   run to summary.txt there.
%
%   Simulation:   exp_save(S, runs, f)      runs from exp_run, f = figure handle(s) from exp_plot
%   Lab PC:       exp_save(S)               after a hardware run: grabs logdata/logtime (if the
%                                           model has the To Workspace blocks) and the scope logs
%                                           Rotor_position_scope / Rotor_speed_scope (if the scopes'
%                                           "Log data to workspace" is on), plus gains and references.
%
%   Files:  <name>_<mode>_<yyyyMMdd_HHmmss>.mat  (+ _figN.png)  and  summary.txt

if nargin < 2, runs = []; end
if nargin < 3, figs = []; end
if ~exist(S.outdir, 'dir'), mkdir(S.outdir); end
stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
base  = fullfile(S.outdir, sprintf('%s_%s_%s', S.name, S.mode, stamp));

meta = struct('name', S.name, 'mode', S.mode, 'law', S.law, 'rate', S.rate, 'wn', S.wn, ...
              'zeta', S.zeta, 'x0', S.x0, 'notes', {S.notes}, 'when', stamp, 'matlab', version);
for v = {'Kp', 'Kd', 'Ki', 'Ts', 'tmax', 'meas_on', 'w_tau', 'U_v', 'U_h'}
    if evalin('base', sprintf('exist(''%s'', ''var'')', v{1}))
        meta.(v{1}) = evalin('base', v{1});
    end
end

if ~isempty(runs)
    save([base '.mat'], 'runs', 'meta');
else
    logs = struct();
    for v = {'logdata', 'logtime', 'Rotor_position_scope', 'Rotor_speed_scope'}
        if evalin('base', sprintf('exist(''%s'', ''var'')', v{1}))
            logs.(v{1}) = evalin('base', v{1});
        end
    end
    if isempty(fieldnames(logs))
        warning('exp_save:nologs', ['no logged data in the workspace: the model has no To Workspace ' ...
                 'blocks and the scopes do not log.  Switch on "Log data to workspace" in both scopes ' ...
                 '(scope > Configuration Properties > Logging) and run again.  Gains and references are saved.']);
    else
        fprintf('  logged variables saved: %s\n', strjoin(fieldnames(logs)', ', '));
    end
    save([base '.mat'], 'logs', 'meta');
end

for k = 1:numel(figs)
    try
        print(figs(k), '-dpng', '-r110', sprintf('%s_fig%d.png', base, k));
    catch err
        warning('exp_save:fig', 'figure %d not saved: %s', k, err.message);
    end
end

% one line per run in summary.txt
sf = fullfile(S.outdir, 'summary.txt');
new = ~exist(sf, 'file');
fid = fopen(sf, 'a');
if new
    fprintf(fid, '%-16s %-4s %-34s %-4s %-5s %6s  %8s %8s  %8s %8s  %8s %8s  %6s %6s  %5s\n', ...
            'when', 'mode', 'run', 'law', 'rate', 'wn', 'Kp', 'Kd', 'e_rms_y', 'e_rms_p', 'e_pk_y', 'e_pk_p', 'Vch_m', 'Vch_t', 'Vmax');
end
if isempty(runs)
    fprintf(fid, '%-16s %-4s %-34s %-4s %-5s %s  %8.4f %8.4f  (hardware run, see .mat)\n', ...
            stamp, S.mode, S.name, S.law, S.rate, wnText(S.rate, S.wn), meta.Kp, meta.Kd);
else
    for k = 1:numel(runs)
        r = runs(k);
        fprintf(fid, '%-16s %-4s %-34s %-4s %-5s %s  %8.4f %8.4f  %8.4f %8.4f  %8.4f %8.4f  %6.2f %6.2f  %5.1f\n', ...
                stamp, S.mode, r.label, r.law, r.rate, wnText(r.rate, r.wn), r.gains(1), r.gains(2), ...
                r.rms_e, r.peak_e, r.Vchatter, max(r.Vpeak));
    end
end
fclose(fid);
fprintf('  saved %s.mat  (+%d png), summary: %s\n', base, numel(figs), sf);
end

function s = wnText(rate, wn)
if strcmp(rate, 'lpf2'), s = sprintf('%6g', wn); else, s = '     -'; end
end
