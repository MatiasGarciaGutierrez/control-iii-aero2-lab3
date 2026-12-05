%INTERPRETATION_NUMBERS  Numbers used in the "What run X.Y shows" paragraphs of Exercise 6
%  (report/chapters/Part2-2.tex).  Reads the hardware scope prints only (plus one optional
%  offline simulation of run 4.0 with run 3.1's gains, SIM_KI = true; the model is not saved).
%    A  runs 1.0/1.1: motion after each hand push, time constant vs J/Kd, yaw after a push,
%       slow drifts compared with G*sin(theta)
%    B  runs 2.0/2.1/0.0: size of each push and recovery time vs the linear design loop
%    C  scaling 20 % / 50 % / full: RMS error relative to the reference amplitude
%    D  damping ratio of the linearised loop for the two gain sets
%    E  run 3.1: when the pitch torque request exceeds what the rotors can give, yaw departure
%    F  run 4.0: 0.2 Hz fit, spectrum of the rest (harmonics? sidebands?), linear predictions,
%       1.1 Hz content of the other runs
here = fileparts(mfilename('fullpath'));  root = fileparts(here);  addpath(root);
figdir = fullfile(root, '..', 'Part2HardwareRun', 'output_figures');
SIM_KI = true;
Jph = 0.6407; Jth = 0.7164; G = 0.0254;
Kp0 = 2.5626; Kd0 = 2.6373; wn = 5.83/3;           % design gains, wn of the design loop
tauMaxPitch = 1.37;                                % largest pitch torque at 24 V (Ex. 5(a))

%% A  runs 1.0 / 1.1
A = {'1.0', 'run1.0-dampening.fig', Kd0/2, 'run1.0-1.1/run1_0.m'; ...
     '1.1', 'run1.1-heavier-dampening.fig', Kd0, 'run1.0-1.1/run1_1.m'};
fprintf('A) damping injection only.  J_theta/Kd: %.2f s (Kd/2), %.2f s (Kd)\n', Jth/(Kd0/2), Jth/Kd0);
for r = 1:2
    [~, hw] = read_hw_fig(fullfile(figdir, A{r, 2}));
    D = getDisturb(fullfile(root, A{r, 4}));
    t = hw.t; th = hw.q(:, 2); ps = hw.q(:, 1);
    v = gradient(movmean(th, 51), t);               % pitch rate, 0.1 s smoothing
    fprintf(' run %s (Kd = %.2f)\n', A{r, 1}, A{r, 3});
    for k = 1:size(D, 1)
        a = D(k, 1); b = D(k, 2);
        tEnd = min([b + 8; D(D(:, 1) > b, 1); t(end)]);      % up to the next push
        m = t >= b & t <= tEnd;
        v0 = mean(v(t >= b + 0.05 & t <= b + 0.25));
        % time until the pitch speed falls below 10 % of v0 (or the window ends)
        i = find(m & abs(v) < 0.1*abs(v0) & t > b + 0.1, 1);
        if isempty(i), tStop = NaN; else, tStop = t(i) - b; end
        % exponential fit theta = c + d*exp(-(t-b)/T) on the first 4 s after the push
        mf = t >= b & t <= min(b + 4, tEnd);
        T = fminbnd(@(T) expRes(t(mf) - b, th(mf), T), 0.05, 20);
        fprintf('   push %4.1f-%4.1f s: theta %+5.2f -> %+5.2f rad, v after %+6.3f rad/s, ', ...
                a, b, th(find(t >= a, 1)), th(find(t >= b, 1)), v0);
        fprintf('|v|<10%% after %4.1f s, fitted T %4.2f s (J/T = %.2f N m s/rad), travel in 4 s %+5.2f rad; ', ...
                tStop, T, Jth/T, th(find(t >= min(b + 4, tEnd), 1)) - th(find(t >= b, 1)));
        fprintf('yaw step %+6.3f rad, yaw change 3 s after %+6.3f rad\n', ...
                ps(find(t >= b, 1)) - ps(find(t >= a, 1)), ...
                ps(find(t >= min(b + 3, tEnd), 1)) - ps(find(t >= b, 1)));
    end
end
dr = readtable(fullfile(root, 'run1.0-1.1', 'drift_analysis.csv'));
fprintf(' quiet drifts: Kd*v / (G sin theta), and whether the motion points away from theta = 0\n');
for k = 1:height(dr)
    fprintf('   run %.1f %4.1f-%4.1f s: theta %+5.2f, Kd*v %+6.3f N m = %+5.1f G sin(theta), away from 0: %d\n', ...
        dr.run(k), dr.t0(k), dr.t1(k), dr.theta_mean_rad(k), dr.tau_res_pitch_Nm(k), ...
        dr.tau_res_pitch_Nm(k)/dr.G_sin_theta_Nm(k), sign(dr.v_pitch_rad_s(k)) == sign(dr.theta_mean_rad(k)));
end

%% B  pushes in the step runs
B = {'2.0', 'run2.0-20percentU.fig', 'run2.0-2.1/run2_0.m'; ...
     '2.1', 'run2.1-50percentU.fig', 'run2.0-2.1/run2_1.m'; ...
     '0.0', 'run0.0-NothingChanged.fig', 'run0.0/run0_0.m'};
fprintf('\nB) pushes with the design gains (pitch error e = ref - theta)\n');
for r = 1:3
    [ref, hw] = read_hw_fig(fullfile(figdir, B{r, 2}));
    D = getDisturb(fullfile(root, B{r, 3}));
    t = hw.t; e = ref.q(:, 2) - hw.q(:, 2); ey = ref.q(:, 1) - hw.q(:, 1);
    for k = 1:size(D, 1)
        a = D(k, 1); b = D(k, 2);
        e0 = mean(e(t >= a - 0.5 & t < a));
        m = t >= a & t <= b + 2;
        [dp, i] = max(abs(e(m) - e0)); tm = t(m); tp = tm(i);
        dev = e - e0;
        sgn = sign(dev(find(t >= tp, 1)));
        % recovery: deviation back below 0.02 rad (and below 10 % of the peak)
        j = find(t > tp & abs(dev) < max(0.02, 0.1*dp), 1);
        trec = t(j) - tp;
        ov = max(-sgn*dev(t > tp & t <= b + 2));          % deviation of the opposite sign
        tlin = fzero(@(x) (1 + wn*x).*exp(-wn*x) - max(0.02, 0.1*dp)/dp, [0.01 20]);
        fprintf('  run %s push at %.1f s: pitch deviation %.3f rad (peak at %.2f s), back within %.3f rad after %.2f s ', ...
            B{r, 1}, a, dp, tp, max(0.02, 0.1*dp), trec);
        OS = max(ov, 0)/dp;                                % overshoot ratio -> damping ratio
        zeta = -log(OS)/sqrt(pi^2 + log(OS)^2);           % (2nd order, released from rest)
        fprintf('(linear design loop from rest: %.2f s), opposite overshoot %.3f rad = %.0f %% -> zeta %.2f; peak yaw error in band %.3f rad\n', ...
            tlin, max(ov, 0), 100*OS, zeta, max(abs(ey(t >= a & t <= b))));
    end
end

%% C  scaling: RMS error outside the bands relative to the largest |reference|
S = readtable(fullfile(root, 'results_summary.csv'), 'TextType', 'string');
C = {'2.0', 'run2.0-20percentU.fig'; '2.1', 'run2.1-50percentU.fig'; '0.0', 'run0.0-NothingChanged.fig'; '3.0', 'run3.0.fig'};
fprintf('\nC) RMS error outside the bands / max|reference|  (yaw, pitch), device | simulation\n');
for r = 1:4
    [ref, ~] = read_hw_fig(fullfile(figdir, C{r, 2}));
    s = S(S.run == "run" + C{r, 1}, :);
    amp = max(abs(ref.q), [], 1);
    fprintf('  run %s  amp %.2f/%.2f rad: device %4.1f %% / %4.1f %%   simulation %4.2f %% / %4.2f %%\n', C{r, 1}, amp, ...
        100*s.hw_rms_yaw_exdist/amp(1), 100*s.hw_rms_pitch_exdist/amp(2), ...
        100*s.sim_rms_yaw_exdist/amp(1), 100*s.sim_rms_pitch_exdist/amp(2));
end

%% D  damping ratio of the linearised loop m*s^2 + Kd*s + Kp (theta = 0)
fprintf('\nD) zeta = Kd/(2 sqrt(m Kp)), yaw (m = %.3f) / pitch (m = %.3f)\n', Jph, Jth);
fprintf('  design  Kp = 2.56, Kd = 2.64: %.2f / %.2f\n', Kd0/(2*sqrt(Jph*Kp0)), Kd0/(2*sqrt(Jth*Kp0)));
fprintf('  last lab Kp = 2.5,  Kd = 2   : %.2f / %.2f\n', 2/(2*sqrt(Jph*2.5)), 2/(2*sqrt(Jth*2.5)));

% model coupling yaw -> pitch in run 2.1: Coriolis term 0.5*(Jph-jph)*sin(2 theta)*dpsi^2 at the
% largest yaw reference speed, and the pitch error K_p needs to balance it
[ref, hw] = read_hw_fig(fullfile(figdir, 'run2.1-50percentU.fig'));
dps = gradient(ref.q(:, 1), ref.t);
cqt = 0.5*(Jph - 0.01)*abs(sin(2*hw.q(:, 2))).*dps.^2;  [cq, i] = max(cqt);
fprintf('  run 2.1: max |dpsi_ref| %.3f rad/s; largest Coriolis term %.4f N m at %.1f s (dpsi_ref %.3f, theta %.2f) -> e = %.4f rad\n', ...
        max(abs(dps)), cq, ref.t(i), dps(i), hw.q(i, 2), cq/Kp0);

%% E  run 3.1
[ref, hw] = read_hw_fig(fullfile(figdir, 'run3.1-WithKiOn.fig'));
k = 1:numel(hw.t) - 1;  t = hw.t(k);                % last sample = stop
e = ref.q(k, :) - hw.q(k, :);  z = cumtrapz(t, e);
req = 2.5*e(:, 2) + 1*z(:, 2);                      % pitch Kp*e + Ki*int(e) [N m]
i1 = find(abs(req) > tauMaxPitch, 1);
i2 = find(abs(e(:, 1)) > 0.05, 1);
[~, i3] = max(hw.q(k, 1));
fprintf('\nE) run 3.1: pitch request Kp e + Ki int e exceeds %.2f N m at %.1f s; |yaw error| > 0.05 rad from %.1f s;\n', ...
        tauMaxPitch, t(i1), t(i2));
fprintf('   yaw maximum %.2f rad at %.1f s; Ki*int(yaw error) there %+.2f N m; pitch request at %.1f s: %.2f N m\n', ...
        hw.q(i3, 1), t(i3), z(i3, 1), t(i2), req(i2));

%% F  run 4.0
[ref, hw] = read_hw_fig(fullfile(figdir, 'run4.0-sinewavetracking.fig'));
t = hw.t; m = t >= 10; f0 = 0.2; ax = {'yaw', 'pitch'};
fprintf('\nF) run 4.0, t >= 10 s\n');
for a = 1:2
    [g, ph, res] = sineFit(t(m), ref.q(m, a), hw.q(m, a), f0);
    N = numel(res); nf = 8*2^nextpow2(N);
    X = abs(fft(res - mean(res), nf))*2/N;  fr = (0:nf-1)'/(nf*0.002);
    sel = fr > 0.3 & fr < 5;  [pk, ip] = max(X.*sel);  fpk = fr(ip);
    Y = abs(fft(hw.q(m, a) - mean(hw.q(m, a))))*2/N;  fy = (0:N-1)'/(N*0.002);   % 0.02 Hz bins
    amp = @(f) max(Y(abs(fy - f) < 0.011));
    fprintf('  %-5s 0.2 Hz: gain %.2f, phase %+5.1f deg | strongest other line %.3f Hz (%.2f x 0.2 Hz), amplitude %.3f rad\n', ...
        ax{a}, g, ph, fpk, fpk/f0, pk);
    fprintf('        amplitudes [rad]: 0.2 Hz %.3f | harmonics 0.4 %.4f, 0.6 %.4f, 0.8 %.4f, 1.0 %.4f, 1.2 %.4f | 0.9 %.4f, 1.1 %.4f, 1.3 %.4f\n', ...
        amp(0.2), amp(0.4), amp(0.6), amp(0.8), amp(1.0), amp(1.2), amp(0.9), amp(1.1), amp(1.3));
end
% frequency of the oscillation before the reference starts (0.5-2 s): zero crossings of pitch
mb = t >= 0.5 & t < 2;  x = hw.q(mb, 2) - mean(hw.q(mb, 2));  tb = t(mb);
zc = tb(find(diff(sign(x)) ~= 0));
fprintf('  pitch before 2 s: %d zero crossings in %.2f s -> about %.2f Hz\n', numel(zc), zc(end) - zc(1), ...
        (numel(zc) - 1)/2/(zc(end) - zc(1)));
% linear one-axis prediction at 0.2 Hz: q/q* = (Kd s^2 + Kp s + Ki)/(m s^3 + Kd s^2 + Kp s + Ki)
s = 1j*2*pi*f0;
for gset = {[Kp0 Kd0 0], [2.5 2 1]}
    gk = gset{1};
    for a = 1:2
        mm = [Jph Jth]; H = (gk(2)*s^2 + gk(1)*s + gk(3))/(mm(a)*s^3 + gk(2)*s^2 + gk(1)*s + gk(3));
        fprintf('  linear model Kp %.2f Kd %.2f Ki %d, %-5s: gain %.2f, phase %+5.1f deg\n', gk, ax{a}, abs(H), rad2deg(angle(H)));
    end
end
% 0.8-1.5 Hz content of the other runs (band-pass by FFT), outside their bands
O = {'2.0', 'run2.0-20percentU.fig', [0 14.4];'2.1', 'run2.1-50percentU.fig', [0 46]; ...
     '0.0', 'run0.0-NothingChanged.fig', [0 21]; '3.0', 'run3.0.fig', [0 60]; ...
     '3.1', 'run3.1-WithKiOn.fig', [0 3.6]; '4.0', 'run4.0-sinewavetracking.fig', [0 60]};
fprintf('  RMS of the 0.8-1.5 Hz band of the measured angle (yaw/pitch) [rad]:\n');
for r = 1:size(O, 1)
    [~, h] = read_hw_fig(fullfile(figdir, O{r, 2}));
    w = h.t >= O{r, 3}(1) & h.t <= O{r, 3}(2);
    fprintf('    run %s (%2.0f-%2.0f s): %.4f / %.4f\n', O{r, 1}, O{r, 3}, bandRms(h.q(w, 1)), bandRms(h.q(w, 2)));
end

%% F2  optional: simulation of run 4.0 with run 3.1's gains (Kp 2.5, Kd 2, Ki 1)
if SIM_KI
    cd(root);  nlc_setup
    t = U_v.Time;  env = (1 - (1 + (t-2)/2.5).*exp(-(t-2)/2.5)).*(t >= 2);
    U_v = timeseries(0.5*sin(2*pi*0.2*(t-2)).*env, t);
    U_h = timeseries(0.3*sin(2*pi*0.2*(t-2)).*env, t);
    Kp = 2.5; Kd = 2; Ki = 1;                                       %#ok<NASGU>
    clear t env A B C D O S dr hw ref e z req m mb x zc tb gset gk H mm s
    Sk = sim_run();
    ms = Sk.t >= 10;
    fprintf('\nF2) simulation of run 4.0 with Kp 2.5, Kd 2, Ki 1 (t >= 10 s)\n');
    for a = 1:2
        [g, ph, res] = sineFit(Sk.t(ms), Sk.ref.q(ms, a), Sk.sim.q(ms, a), 0.2);
        fprintf('  %-5s gain %.2f, phase %+5.1f deg, rest RMS %.4f rad, 0.8-1.5 Hz RMS %.4f rad\n', ...
            ax{a}, g, ph, rms(res), bandRms(Sk.sim.q(ms, a)));
    end
end

%% helpers
function D = getDisturb(file)
% the DISTURB table at the top of a run script (evaluated from its text)
txt = regexprep(fileread(file), '%[^\n]*', '');        % drop comments
i = strfind(txt, 'DISTURB = ');  txt = txt(i(1) + 10:end);
j = find(txt == ';', 1);
D = eval(txt(1:j - 1));
end

function r = expRes(x, y, T)
A = [ones(size(x)) exp(-x/T)];
r = sum((y - A*(A\y)).^2);
end

function [g, ph, res] = sineFit(t, r, q, f)
w = 2*pi*f;
A = [sin(w*t) cos(w*t) ones(size(t))];
cr = A\r;  cq = A\q;
g = hypot(cq(1), cq(2))/hypot(cr(1), cr(2));
ph = mod(rad2deg(angle(complex(cq(1), cq(2))) - angle(complex(cr(1), cr(2)))) + 180, 360) - 180;
res = q - A*cq;
end

function r = bandRms(x)
% RMS of the 0.8-1.5 Hz part of x (sampled at 2 ms), by zeroing the other FFT bins
N = numel(x);  X = fft(x - mean(x));  f = (0:N-1)'/(N*0.002);  f = min(f, 500 - f);
X(f < 0.8 | f > 1.5) = 0;
r = rms(real(ifft(X)));
end
