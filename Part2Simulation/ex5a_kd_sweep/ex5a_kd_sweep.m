%EX5A_KD_SWEEP  Exercise 5(a): PD + gravity compensation with Kd x {1, 4, 16, 64}.
%   Model ../lin_feedback_simplified.slx as on disk (PD + gravity line), base workspace
%   ../nlc_setup.m (= the device run: course profile, meas_on = 1), Kp = 2.5626 fixed, Ki = 0.
%   The model on disk is never saved.
%   Error e = q - q*, per axis [yaw pitch].
%   Outputs in this folder: ex5a_results.mat, ex5a_metrics.txt, ex5a_errors.png,
%   ex5a_voltage.png; the figures are also copied to ../../report/images/.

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

base = setupVars(p2);
fac  = [1 4 16 64];

if bdIsLoaded(mdl), close_system(mdl, 0); end
load_system(fullfile(p2, [mdl '.slx']));
c2 = onCleanup(@() close_system(mdl, 0));           % never saved
ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [mdl '/MATLAB Function']);
assert(contains(ch(1).Script, 'tau=Gamma_inv*(v+Grav);'), 'block on disk is not the PD + gravity law');

R = struct([]);
for k = 1:numel(fac)
    in = Simulink.SimulationInput(mdl);
    f = fieldnames(base);
    for j = 1:numel(f), in = in.setVariable(f{j}, base.(f{j})); end
    in = in.setVariable('Kd', fac(k)*base.Kd).setVariable('Ki', 0);
    out = sim(in);
    d = out.logdata;  t = out.logtime;
    if isstruct(d), d = d.signals.values; end
    if isstruct(t), t = t.signals.values; end
    r = struct();
    r.fac  = fac(k);
    r.name = sprintf('K_d \\times %d', fac(k));
    r.Kp   = base.Kp;  r.Kd = fac(k)*base.Kd;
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
    n = max(1, round(0.1/base.Ts));                          % fast part of V (< 0.1 s): noise through Kd
    r.Vripple = sqrt(mean((r.V - movmean(r.V, n)).^2, 1));
    ys = r.e(:, 1) - movmean(r.e(:, 1), round(5/base.Ts));   % oscillatory part of the yaw error
    Y  = abs(fft(ys - mean(ys)));  fr = (0:numel(ys)-1)'/(numel(ys)*base.Ts);
    ok = fr > 0.2 & fr < 20;  [~, i] = max(Y .* ok);
    r.fosc = fr(i);  r.Aosc = sqrt(2)*rms(ys);               % dominant frequency [Hz], amplitude [rad]
    fprintf('Kd x %2d  yaw oscillation: dominant %.3f Hz, amplitude ~%.4f rad\n', fac(k), r.fosc, r.Aosc);
    fprintf('Kd x %2d  RMS %.5f %.5f  peak %.5f %.5f  max|V| %.2f  sat %.2f %%  V ripple %.2f %.2f V\n', ...
            fac(k), r.rms, r.peak, r.maxV, r.pctSat, r.Vripple);
    R = [R, r]; %#ok<AGROW>
end

fid = fopen(fullfile(here, 'ex5a_metrics.txt'), 'w');
for f = [1 fid]
    fprintf(f, 'Ex. 5(a), PD + gravity, Kp = %.4f, Ki = 0, course profile 0-60 s, meas_on = 1, e = q - q*\n', base.Kp);
    fprintf(f, '%6s %8s | %9s %9s | %9s %9s | %7s %8s | %s\n', 'factor', 'Kd', 'RMS yaw', 'RMS pitch', ...
            'peak yaw', 'peak pit', 'max|V|', '% at 24V', 'V ripple main/tail (RMS of V - 0.1 s mean)');
    for k = 1:numel(R)
        fprintf(f, '%6d %8.4f | %9.5f %9.5f | %9.5f %9.5f | %7.2f %8.2f | %.2f / %.2f V\n', ...
                R(k).fac, R(k).Kd, R(k).rms, R(k).peak, R(k).maxV, R(k).pctSat, R(k).Vripple);
    end
end
fclose(fid);
save(fullfile(here, 'ex5a_results.mat'), 'R');

%% figures
z   = struct('t', R(1).t, 'q', zeros(numel(R(1).t), 2));
tr  = struct('t', {R.t}, 'q', {R.e}, 'label', {R.name});
lim = max(abs(vertcat(R.e)), [], 1) * 1.1;
f = scope_plot(z, tr, 'Legend', true, 'YLim', [-lim(1) lim(1); -lim(2) lim(2)], ...
               'YLabels', {'yaw error e_\psi [rad]', 'pitch error e_\theta [rad]'});
lg = findobj(f, 'Type', 'Legend');
lg.String{1} = 'e = 0';                        % the yellow "reference" of an error plot
exportgraphics(f, fullfile(here, 'ex5a_errors.png'), 'Resolution', 200, 'BackgroundColor', 'current');
% voltages, window 24-30 s (yaw step at 25 s); yellow line = the +24 V limit
z   = struct('t', R(1).t, 'q', 24*ones(numel(R(1).t), 2));
tr  = struct('t', {R.t}, 'q', {R.V}, 'label', {R.name});
f = scope_plot(z, fliplr(tr), 'Legend', true, 'YLim', [-26 26; -26 26], 'XLim', [24 30], ...
               'YLabels', {'V_1 main [V]', 'V_2 tail [V]'});
lg = findobj(f, 'Type', 'Legend');
lg.String{1} = '+24 V limit';
exportgraphics(f, fullfile(here, 'ex5a_voltage.png'), 'Resolution', 200, 'BackgroundColor', 'current');
copyfile(fullfile(here, 'ex5a_errors.png'),  fullfile(imgd, 'part2_ex5a_errors.png'));
copyfile(fullfile(here, 'ex5a_voltage.png'), fullfile(imgd, 'part2_ex5a_voltage.png'));
close all;

function W = setupVars(p2)
run(fullfile(p2, 'nlc_setup.m'));
clear p2
v = who;
W = struct();
for k = 1:numel(v), W.(v{k}) = eval(v{k}); end
end
