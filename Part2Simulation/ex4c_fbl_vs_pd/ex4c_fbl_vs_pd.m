%EX4C_FBL_VS_PD  Exercise 4(c): PD + gravity compensation vs feedback linearization.
%   Model ../lin_feedback_simplified.slx, base workspace ../nlc_setup.m (= the device run:
%   60 s course profile, meas_on = 1, speed-loop gains 0.8 / 10 / 0.5).
%   The model on disk is never saved. The FBL law is restored IN MEMORY only by replacing the
%   last line of the MATLAB Function block.
%
%   Runs
%     PD   tau = Gamma_inv*(v+Grav)          Kp = 2.5626  Kd = 2.6373  Ki = 0   (Ex. 4(b), device)
%     FBL  tau = Gamma_inv*(M*v+C+Grav)      Kp = 2.5     Kd = 2       Ki = 1   (last lab, device)
%     FBL  same law                          Kp = 4.32    Kd = 3.6     Ki = 1.728 (p_out = 1.2)
%   Error e = q - q* (measured angle minus reference), per axis [yaw pitch].
%   Outputs in this folder: ex4c_results.mat, ex4c_metrics.txt, ex4c_errors.png,
%   ex4c_errors_pout.png; the two figures are also copied to ../../report/images/.

here = fileparts(mfilename('fullpath'));
p2   = fileparts(here);
imgd = fullfile(fileparts(p2), 'report', 'images');
addpath(p2);
mdl  = 'lin_feedback_simplified';

cache = fullfile(tempdir, sprintf('lab3_simC_%d', feature('getpid')));
if ~exist(cache, 'dir'), mkdir(cache); end
oldCfg = Simulink.fileGenControl('getConfig');
Simulink.fileGenControl('set', 'CacheFolder', cache, 'CodeGenFolder', cache);
c1 = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', oldCfg));

base = setupVars(p2);                    % nlc_setup.m variables
pdLine  = 'tau=Gamma_inv*(v+Grav);';
fblLine = 'tau=Gamma_inv*(M*v+C+Grav);';  % = commented original inv(Gamma)*(M*v+C+Grav), D = 0

runs = struct('name', {'PD + gravity', 'FBL, last-lab gains', 'FBL, p_{out} = 1.2'}, ...
              'law',  {'pd', 'fbl', 'fbl'}, ...
              'Kp',   {base.Kp, 2.5, 3*1.2^2}, ...
              'Kd',   {base.Kd, 2,   3*1.2}, ...
              'Ki',   {0,       1,   1.2^3});
R = struct([]);
for k = 1:numel(runs)
    r = simOnce(mdl, p2, base, runs(k), pdLine, fblLine);
    R = [R, r]; %#ok<AGROW>
end

%% table
fid = fopen(fullfile(here, 'ex4c_metrics.txt'), 'w');
for f = [1 fid]
    fprintf(f, 'Ex. 4(c), course profile 0-60 s, meas_on = 1, e = q - q*\n');
    fprintf(f, '%-22s %7s %7s %7s | %9s %9s | %9s %9s | %7s %8s\n', 'run', 'Kp', 'Kd', 'Ki', ...
            'RMS yaw', 'RMS pitch', 'peak yaw', 'peak pit', 'max|V|', '% at 24V');
    for k = 1:numel(R)
        fprintf(f, '%-22s %7.4f %7.4f %7.4f | %9.5f %9.5f | %9.5f %9.5f | %7.2f %8.2f\n', ...
                R(k).name, R(k).Kp, R(k).Kd, R(k).Ki, R(k).rms, R(k).peak, R(k).maxV, R(k).pctSat);
    end
end
fclose(fid);
save(fullfile(here, 'ex4c_results.mat'), 'R');

%% figures (shared scope style of ../scope_plot.m)
plotErr(R([1 2]), fullfile(here, 'ex4c_errors.png'));
plotErr(R([1 3]), fullfile(here, 'ex4c_errors_pout.png'));
copyfile(fullfile(here, 'ex4c_errors.png'),      fullfile(imgd, 'part2_ex4c_errors.png'));
copyfile(fullfile(here, 'ex4c_errors_pout.png'), fullfile(imgd, 'part2_ex4c_errors_pout.png'));
close all;

% ------------------------------------------------------------------------------------------
function plotErr(R, file)
z   = struct('t', R(1).t, 'q', zeros(numel(R(1).t), 2));
tr  = struct('t', {R.t}, 'q', {R.e}, 'label', {R.name});
lim = max(abs(vertcat(R.e)), [], 1) * 1.1;
f = scope_plot(z, tr, 'Legend', true, 'YLim', [-lim(1) lim(1); -lim(2) lim(2)], ...
               'YLabels', {'yaw error e_\psi [rad]', 'pitch error e_\theta [rad]'});
lg = findobj(f, 'Type', 'Legend');
lg.String{1} = 'e = 0';                       % the yellow "reference" of an error plot
exportgraphics(f, file, 'Resolution', 200, 'BackgroundColor', 'current');
end

function W = setupVars(p2)
run(fullfile(p2, 'nlc_setup.m'));
clear p2
v = who;
W = struct();
for k = 1:numel(v), W.(v{k}) = eval(v{k}); end
end

function r = simOnce(mdl, p2, base, run, pdLine, fblLine)
if bdIsLoaded(mdl), close_system(mdl, 0); end
load_system(fullfile(p2, [mdl '.slx']));
c = onCleanup(@() close_system(mdl, 0));           % never saved
ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [mdl '/MATLAB Function']);
ch = ch(1);
assert(contains(ch.Script, pdLine), 'block on disk does not contain the PD line');
if strcmp(run.law, 'fbl')
    ch.Script = regexprep(ch.Script, 'tau=Gamma_inv\*\(v\+Grav\);[^\n]*', fblLine);
    assert(contains(ch.Script, fblLine));
end
in = Simulink.SimulationInput(mdl);
f = fieldnames(base);
for k = 1:numel(f), in = in.setVariable(f{k}, base.(f{k})); end
in = in.setVariable('Kp', run.Kp).setVariable('Kd', run.Kd).setVariable('Ki', run.Ki);
out = sim(in);
d = out.logdata;  t = out.logtime;
if isstruct(d), d = d.signals.values; end
if isstruct(t), t = t.signals.values; end
r = run;
r.t    = t(:);
r.ref  = d(:, [1 3]);
r.q    = d(:, [2 4]);
r.e    = r.q - r.ref;
r.w    = d(:, [5 6]);
r.V    = d(:, [7 8]);
r.rms  = sqrt(mean(r.e.^2, 1));
r.peak = max(abs(r.e), [], 1);
r.maxV = max(abs(r.V(:)));
r.pctSat = 100*mean(any(abs(r.V) >= 24 - 1e-6, 2));
fprintf('%-22s RMS %.5f %.5f  peak %.5f %.5f  max|V| %.2f  sat %.2f %%\n', ...
        r.name, r.rms, r.peak, r.maxV, r.pctSat);
end
