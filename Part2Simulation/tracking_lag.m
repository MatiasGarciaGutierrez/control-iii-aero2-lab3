%TRACKING_LAG  Extra numbers quoted in the report (run after run_all).
%  1) Time shift between measured angle and reference for the step-profile runs: the shift s
%     that minimises RMS(q(t) - ref(t - s)) outside the hand-disturbance intervals
%     (s > 0: the angle lags the reference, s < 0: it runs ahead).  Device and simulation.
%  2) Run 4.0: amplitude ratio and phase of the 0.2 Hz component (least-squares sine fit,
%     10 s to the end), device and simulation, and the RMS of what is left (other frequencies).
here = fileparts(mfilename('fullpath'));
figdir = fullfile(here, '..', 'Part2HardwareRun', 'output_figures');
runs = {'0.0', 'run0.0', 'run0.0-NothingChanged.fig'; '2.0', 'run2.0-2.1', 'run2.0-20percentU.fig'; ...
        '2.1', 'run2.0-2.1', 'run2.1-50percentU.fig'; '3.0', 'run3.0-3.1', 'run3.0.fig'};
shifts = -1.5:0.01:1.5;
ax = {'yaw', 'pitch'};
fprintf('time shift of the angle w.r.t. the reference [s] (>0 lag, <0 ahead)\n');
for r = 1:size(runs, 1)
    [ref, hw] = read_hw_fig(fullfile(figdir, runs{r, 3}));
    L = load(fullfile(here, runs{r, 2}, ['run' runs{r, 1} '_sim.mat']), 'ref', 'sim', 'DISTURB');
    for a = 1:2
        sh = [bestShift(ref.t, ref.q(:, a), hw.q(:, a), L.DISTURB, shifts), ...
              bestShift(L.ref.t, L.ref.q(:, a), L.sim.q(:, a), L.DISTURB, shifts)];
        fprintf('  run %s %-5s  device %+5.2f s   simulation %+5.2f s\n', runs{r, 1}, ax{a}, sh);
    end
end

[ref, hw] = read_hw_fig(fullfile(figdir, 'run4.0-sinewavetracking.fig'));
L = load(fullfile(here, 'run4.0', 'run4.0_sim.mat'), 'ref', 'sim');
fprintf('\nrun 4.0, 0.2 Hz component (fit over t >= 10 s)\n');
for a = 1:2
    [gh, ph, resh] = sineFit(ref.t, ref.q(:, a), hw.q(:, a));
    [gs, ps, ress] = sineFit(L.ref.t, L.ref.q(:, a), L.sim.q(:, a));
    fprintf('  %-5s device: gain %.3f, phase %+6.1f deg (%+.2f s), rest RMS %.3f rad | simulation: gain %.3f, phase %+6.1f deg, rest RMS %.4f rad\n', ...
            ax{a}, gh, ph, -ph/360/0.2, resh, gs, ps, ress);
end
% dominant frequency of what is left on the device
m = hw.t >= 10;
for a = 1:2
    [~, ~, ~, res] = sineFit(ref.t, ref.q(:, a), hw.q(:, a));
    N = numel(res); F = abs(fft(res - mean(res))); fr = (0:N-1)'/(N*0.002);
    k = fr > 0.3 & fr < 5; [~, i] = max(F .* k);
    fprintf('  %-5s device: strongest other component at %.2f Hz\n', ax{a}, fr(i));
end
before = hw.t < 2;
fprintf('  before the reference starts (t < 2 s): device max |yaw| %.3f rad, max |pitch| %.3f rad\n', ...
        max(abs(hw.q(before, 1))), max(abs(hw.q(before, 2))));

% 3) mean yaw error (reference - angle) on the plateaus, where the yaw reference is almost
%    constant (20-25 s and 55-60 s), and the spring torque Kp*e that it leaves unbalanced
fprintf('\nyaw plateau error, mean of (reference - angle) [rad] and Kp*e [N m]\n');
for r = 1:size(runs, 1)
    [ref, hw] = read_hw_fig(fullfile(figdir, runs{r, 3}));
    L = load(fullfile(here, runs{r, 2}, ['run' runs{r, 1} '_sim.mat']), 'gains');
    w = [20 25; 55 60];
    for k = 1:2
        m = hw.t >= w(k, 1) & hw.t <= w(k, 2);
        e = mean(ref.q(m, 1) - hw.q(m, 1));
        fprintf('  run %s  %2d-%2d s: e = %+.4f rad, Kp*e = %+.3f N m\n', runs{r, 1}, w(k, :), e, L.gains.Kp*e);
    end
end

% 4) run 3.1: integral of the pitch error while the pitch is held (what Ki = 1 accumulates)
[ref, hw] = read_hw_fig(fullfile(figdir, 'run3.1-WithKiOn.fig'));
k = 1:numel(hw.t) - 1;                                  % last sample = stop (encoders reset)
e = ref.q(k, 2) - hw.q(k, 2);
ie = cumtrapz(hw.t(k), e);
[m, i] = max(ie);
fprintf('\nrun 3.1 pitch: max of int(e) = %.2f rad s at %.1f s (Ki*int = %.2f N m); max Kp*e = %.2f N m\n', ...
        m, hw.t(i), 1*m, 2.5*max(e));

function s = bestShift(t, r, q, D, shifts)
m = t > 2 & t < t(end) - 2;
for k = 1:size(D, 1), m = m & ~(t >= D(k, 1) & t <= D(k, 2)); end
c = zeros(size(shifts));
for k = 1:numel(shifts)
    rs = interp1(t, r, t - shifts(k), 'linear', 'extrap');
    c(k) = rms(q(m) - rs(m));
end
[~, i] = min(c);
s = shifts(i);
end

function [g, ph, resRms, res] = sineFit(t, r, q)
m = t >= 10;
w = 2*pi*0.2;
A = [sin(w*(t(m) - 2)), cos(w*(t(m) - 2)), ones(nnz(m), 1)];
cr = A \ r(m);  cq = A \ q(m);
g = hypot(cq(1), cq(2)) / hypot(cr(1), cr(2));
ph = rad2deg(angle(complex(cq(1), cq(2))) - angle(complex(cr(1), cr(2))));
ph = mod(ph + 180, 360) - 180;
res = q(m) - A*cq;
resRms = rms(res);
end
