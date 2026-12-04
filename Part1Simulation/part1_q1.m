% Lab 3, Part I, Exercise 1: DC motor with quadratic drag.
% State x = (x1, x2, x3) = (theta, theta_dot, i_a), input u (V).
%   x1' = x2
%   x2' = (KT*x3 - d1*x2 - d2*x2*|x2|)/J
%   x3' = (-Ra*x3 - Ke*x2 + u)/La
% Builds part1_q1_motor.slx (if missing), runs the sine sweep of 1(b), the
% current-feedback run of 1(c), the frequency responses of 1(b)/1(d), and
% exports the figures to ../report/images. Runs from any current folder.

here   = fileparts(mfilename('fullpath'));
imgDir = fullfile(here, '..', 'report', 'images');
model  = 'part1_q1_motor';
modelFile = fullfile(here, [model '.slx']);

% Parameters (SI units)
J = 0.01; KT = 0.2; Ke = 0.2; Ra = 2.0; La = 0.05; d1 = 0.01; d2 = 0.005;
par = struct('J',J,'KT',KT,'Ke',Ke,'Ra',Ra,'La',La,'d1',d1,'d2',d2);

%% Simulink model: u = A sin(omega t) - k x3 drives xdot = f(x) + g(x) u
if ~bdIsLoaded(model)
    if isfile(modelFile)
        load_system(modelFile);
    else
        new_system(model);
        add_block('simulink/Sources/Sine Wave', [model '/Voltage'], ...
            'Amplitude', 'A', 'Frequency', 'omega', 'Position', [30 38 65 68]);
        add_block('simulink/User-Defined Functions/MATLAB Function', ...
            [model '/Motor dynamics'], 'Position', [145 34 295 100]);
        chart = find(sfroot, '-isa', 'Stateflow.EMChart', ...
            'Path', [model '/Motor dynamics']);
        chart.VectorOutputs1D = true;   % needed for the R2021a export
        chart.Script = strjoin({
            'function dx = motor(x,u,J,KT,Ke,Ra,La,d1,d2)'
            '% xdot = f(x) + g(x) u, x = (theta, theta_dot, i_a)'
            'dx = [x(2);'
            '      (KT*x(3) - d1*x(2) - d2*x(2)*abs(x(2)))/J;'
            '      (-Ra*x(3) - Ke*x(2) + u)/La];'
            'end'}, newline);
        names = {'J','KT','Ke','Ra','La','d1','d2'};
        for n = 1:numel(names)
            p = chart.find('-isa','Stateflow.Data','Name',names{n});
            p.Scope = 'Parameter';
        end
        add_block('simulink/Continuous/Integrator', [model '/State'], ...
            'InitialCondition', 'x0', 'Position', [355 49 390 84]);
        add_block('simulink/Signal Routing/Demux', [model '/Components'], ...
            'Outputs', '3', 'Position', [465 112 470 177]);
        add_block('simulink/Math Operations/Gain', [model '/Feedback'], ...
            'Gain', '-k', 'Position', [145 146 190 176], 'Orientation', 'left');
        add_block('simulink/Math Operations/Sum', [model '/Input voltage'], ...
            'Inputs', '++', 'Position', [95 45 115 75]);
        add_block('simulink/Sinks/To Workspace', [model '/Log state'], ...
            'VariableName', 'state', 'SaveFormat', 'Timeseries', ...
            'Position', [470 50 555 80]);
        add_block('simulink/Sinks/To Workspace', [model '/Log voltage'], ...
            'VariableName', 'voltage', 'SaveFormat', 'Timeseries', ...
            'Position', [147 205 240 235]);
        add_line(model, 'Voltage/1', 'Input voltage/1', 'autorouting', 'on');
        add_line(model, 'Feedback/1', 'Input voltage/2', 'autorouting', 'on');
        add_line(model, 'Input voltage/1', 'Motor dynamics/2', 'autorouting', 'on');
        add_line(model, 'Input voltage/1', 'Log voltage/1', 'autorouting', 'on');
        add_line(model, 'Motor dynamics/1', 'State/1', 'autorouting', 'on');
        add_line(model, 'State/1', 'Motor dynamics/1', 'autorouting', 'on');
        add_line(model, 'State/1', 'Components/1', 'autorouting', 'on');
        add_line(model, 'State/1', 'Log state/1', 'autorouting', 'on');
        add_line(model, 'Components/3', 'Feedback/1', 'autorouting', 'on');
        set_param(model, 'Solver', 'ode45', 'RelTol', '1e-8', 'AbsTol', '1e-10');
        save_system(model, modelFile);
    end
end
file21a = fullfile(here, [model '_R2021a.slx']);
if ~isfile(file21a)
    Simulink.exportToVersion(model, file21a, 'R2021a');
end

% Simulation input with all variables set explicitly (no base workspace)
simBase = Simulink.SimulationInput(model);
fn = fieldnames(par);
for n = 1:numel(fn)
    simBase = simBase.setVariable(fn{n}, par.(fn{n}));
end

%% 1(b) Analytic frequency response at rest: G(s) = X3(s)/U(s)
% (J s + d1) X2 = KT X3,  (La s + Ra) X3 = -Ke X2 + U
numI = [J d1];
den  = conv([J d1], [La Ra]) + [0 0 KT*Ke];
Gi = @(w) polyval(numI, 1j*w) ./ polyval(den, 1j*w);
w0    = sqrt(KT*Ke*J/La - d1^2)/J;          % Im Z(j w0) = 0
ReZw0 = Ra + KT*Ke*d1/(d1^2 + J^2*w0^2);    % Re Z(j w0)
wRes  = sqrt(KT*Ke/(J*La));                 % resonance if d1 = 0
[wPk, negPk] = fminbnd(@(w) -abs(Gi(w)), 1, 50, optimset('TolX', 1e-10));
GPk = -negPk;
Hinf = norm(tf(numI, den), inf);
fprintf('\n--- 1(b) analytic ---\n');
fprintf('den(s) = %.6g s^2 + %.6g s + %.6g\n', den);
fprintf('w0 (Im Z = 0)      = %.4f rad/s, Re Z(jw0) = %.5f Ohm, |G(jw0)| = %.5f A/V\n', ...
    w0, ReZw0, abs(Gi(w0)));
fprintf('peak of |G|        = %.5f A/V at %.4f rad/s (norm(G,inf) = %.5f)\n', GPk, wPk, Hinf);
fprintf('d1 = 0 resonance   = %.4f rad/s\n', wRes);
ZPk = 1/Gi(wPk);
fprintf('Z(j wPk)           = %.4f + %.4fj Ohm, angle G(j wPk) = %.2f deg\n', ...
    real(ZPk), imag(ZPk), angle(Gi(wPk))*180/pi);
fprintf('C_m = J/(KT Ke) = %.3f F, R_m = KT Ke/d1 = %.3f Ohm, open-loop poles %s\n', ...
    J/(KT*Ke), KT*Ke/d1, mat2str(roots(den).', 5));

%% 1(b) Numerical L2-gain ratio: u = A sin(w t), 40 periods, from rest
A  = 0.1;                       % V
nP = 40;
freqs = [0.5 1 3 5 8 w0 10 wPk 12 15 20 40 80]';
ratioNL  = zeros(size(freqs));  % nonlinear Simulink model
ratioLin = zeros(size(freqs));  % linearisation, same horizon (lsim)
x2amp    = zeros(size(freqs));
Gtf = tf(numI, den);
for n = 1:numel(freqs)
    w = freqs(n); T = 2*pi/w;
    in = simBase.setVariable('A', A).setVariable('omega', w) ...
        .setVariable('k', 0).setVariable('x0', zeros(3,1)) ...
        .setModelParameter('StopTime', num2str(nP*T, 17), ...
        'MaxStep', num2str(min(0.01, T/200), 17), ...
        'RelTol', '1e-8', 'AbsTol', '1e-10');
    out = sim(in);
    t = out.state.Time; x = out.state.Data; u = out.voltage.Data;
    ratioNL(n) = sqrt(trapz(t, x(:,3).^2) / trapz(t, u.^2));
    x2amp(n) = max(abs(x(t > (nP-5)*T, 2)));
    tl = linspace(0, nP*T, 400*nP + 1)';
    yl = lsim(Gtf, A*sin(w*tl), tl);
    ratioLin(n) = sqrt(trapz(tl, yl.^2) / trapz(tl, (A*sin(w*tl)).^2));
    if abs(w - wPk) < 1e-9
        tPk = t; xPk = x; uPk = u;
    end
end
magG = abs(Gi(freqs));
fprintf('\n--- 1(b) sweep, A = %.2g V, %d periods from rest ---\n', A, nP);
fprintf('%10s %10s %10s %10s %10s\n', 'w (rad/s)', 'sim NL', 'lsim lin', '|G(jw)|', 'max|x2|');
for n = 1:numel(freqs)
    fprintf('%10.4f %10.5f %10.5f %10.5f %10.4f\n', freqs(n), ratioNL(n), ...
        ratioLin(n), magG(n), x2amp(n));
end

%% 1(c) Current feedback u = -k x3 from x(0) = (0, 20, 0)
k = 2;                          % V/A
x0cl = [0; 20; 0];
inCL = simBase.setVariable('A', 0).setVariable('omega', 1) ...
    .setVariable('k', k).setVariable('x0', x0cl) ...
    .setModelParameter('StopTime', '20', 'MaxStep', '2e-4', ...
    'RelTol', '1e-10', 'AbsTol', '1e-12');
out = sim(inCL);
tc = out.state.Time; xc = out.state.Data;
out0 = sim(inCL.setVariable('d2', 0));        % same run without aero drag
t0 = out0.state.Time; xc0 = out0.state.Data;
Sc = 0.5*J*xc(:,2).^2 + 0.5*La*xc(:,3).^2;
I2   = trapz(tc, xc(:,2).*abs(xc(:,2)));      % int x2|x2| dt
I3   = trapz(tc, xc(:,3));                    % int x3 dt
x1inf  = (J*x0cl(2) - d2*I2) / (d1 + KT*Ke/(Ra + k));
x1inf0 = J*x0cl(2) / (d1 + KT*Ke/(Ra + k));
rateS = 2*min(d1/J, (Ra + k)/La);
pCL = roots(conv([J d1], [La Ra+k]) + [0 0 KT*Ke]);
fprintf('\n--- 1(c) u = -%g x3, x(0) = (0,20,0) ---\n', k);
fprintf('x(20 s)             = [%.5f, %.3g, %.3g]\n', xc(end,:));
fprintf('x(20 s), d2 = 0     = [%.5f, %.3g, %.3g]\n', xc0(end,:));
fprintf('int x2|x2| dt       = %.5f rad^2/s\n', I2);
fprintf('int x3 dt           = %.5f A s, -Ke x1(end)/(Ra+k) = %.5f\n', I3, -Ke*xc(end,1)/(Ra+k));
fprintf('momentum balance    = %.5f rad (d2 = 0: %.5f rad)\n', x1inf, x1inf0);
fprintf('S(0) = %.4f J, guaranteed decay rate 2*min(d1/J,(Ra+k)/La) = %.4f 1/s\n', Sc(1), rateS);
fprintf('closed-loop linear poles at rest: %s\n', mat2str(pCL.', 5));
fprintf('drag at x2 = 20: d1*x2 = %.3f N m, d2*x2^2 = %.3f N m\n', d1*20, d2*400);

%% 1(d) Speed map at rest: G_w(s) = X2(s)/U(s)
Gw = tf(KT, den);
GwMonic = tf(KT/den(1), den/den(1));
fprintf('\n--- 1(d) ---\n');
fprintf('G_w(s) = %.6g / (s^2 + %.6g s + %.6g)\n', KT/den(1), den(2)/den(1), den(3)/den(1));
fprintf('Re G_w(jw) < 0 for w > sqrt(%.6g) = %.4f rad/s\n', den(3)/den(1), sqrt(den(3)/den(1)));
fprintf('relative degree: Lg Lf h = KT/(J La) = %.4g\n', KT/(J*La));
fprintf('min Re G_w(jw) = %.4f at %.3f rad/s\n', ...
    min(real(freqresp(GwMonic, logspace(-1,3,2000)))), ...
    fminbnd(@(w) real(polyval(KT,1j*w)/polyval(den,1j*w)), 1, 200));

%% Figures
set(groot, 'defaultAxesFontSize', 11, 'defaultLineLineWidth', 1.3, ...
    'defaultFigureColor', 'w');
% R2025a+ follows the desktop theme: each figure is forced to the light
% theme below (theme() does not exist in R2021a, hence try/catch).
wGrid = logspace(-1, 3, 2000);

% Figure 1: L2-gain ratio vs frequency
f1 = figure('Position', [100 100 760 430], 'Visible', 'off');
try, theme(f1, 'light'); catch, end
semilogx(wGrid, abs(Gi(wGrid)), 'b-'); hold on;
semilogx(freqs, ratioNL, 'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 6);
yline(1/Ra, 'k--', '1/R_a = 0.5 A/V', 'LabelHorizontalAlignment', 'left');
xline(w0, ':', sprintf('\\omega_0 = %.2f', w0), 'LabelVerticalAlignment', 'bottom', ...
    'LabelOrientation', 'horizontal', 'LabelHorizontalAlignment', 'left');
xline(wPk, ':', sprintf('peak %.2f', wPk), 'LabelVerticalAlignment', 'bottom', ...
    'LabelOrientation', 'horizontal');
grid on; xlim([0.1 1000]); ylim([0 0.62]);
xlabel('\omega (rad/s)');
ylabel('||x_3||_{L_2} / ||u||_{L_2}  (A/V)');
legend('|G(j\omega)| (linearised at rest)', ...
    sprintf('Simulated ratio, A = %.1f V, %d periods', A, nP), ...
    'Location', 'northeast');
title('u \rightarrow y = x_3: L_2-gain ratio vs. bound 1/R_a');
exportgraphics(f1, fullfile(imgDir, 'part1_l2_gain.png'), 'Resolution', 200);

% Figure 2: time response at the peak frequency
f2 = figure('Position', [100 100 760 380], 'Visible', 'off');
try, theme(f2, 'light'); catch, end
sel = tPk <= 3;
yyaxis left;  plot(tPk(sel), uPk(sel)); ylabel('u (V)'); ylim([-0.11 0.11]);
yyaxis right; plot(tPk(sel), xPk(sel,3)); ylabel('x_3 = i_a (A)'); ylim([-0.055 0.055]);
grid on; xlabel('t (s)');
title(sprintf('u = %.1f sin(%.2f t) from rest: u and y = x_3', A, wPk));
legend('u', 'x_3', 'Location', 'southeast');
exportgraphics(f2, fullfile(imgDir, 'part1_sine_peak.png'), 'Resolution', 200);

% Figure 3: Bode plots of the two maps (current and speed)
f3 = figure('Position', [100 100 760 520], 'Visible', 'off');
try, theme(f3, 'light'); catch, end
GiW = squeeze(freqresp(Gtf, wGrid)); GwW = squeeze(freqresp(Gw, wGrid));
subplot(2,1,1);
semilogx(wGrid, 20*log10(abs(GiW)), 'b-', wGrid, 20*log10(abs(GwW)), 'm-');
grid on; ylabel('Magnitude (dB)');
legend('x_3/u  (A/V)', 'x_2/u  (rad s^{-1}/V)', 'Location', 'southwest');
title('Rest linearisation: current map vs. speed map');
subplot(2,1,2);
semilogx(wGrid, angle(GiW)*180/pi, 'b-', wGrid, unwrap(angle(GwW))*180/pi, 'm-');
hold on; yline(-90, 'k--'); yline(90, 'k--');
xline(sqrt(den(3)/den(1)), ':', '\surd120 rad/s', 'LabelOrientation', 'horizontal');
grid on; ylim([-190 100]); yticks(-180:45:90);
xlabel('\omega (rad/s)'); ylabel('Phase (deg)');
exportgraphics(f3, fullfile(imgDir, 'part1_bode.png'), 'Resolution', 200);

% Figure 4: closed loop u = -k x3
f4 = figure('Position', [100 100 760 640], 'Visible', 'off');
try, theme(f4, 'light'); catch, end
tEnd = 5; s1 = tc <= tEnd; s0 = t0 <= tEnd;
subplot(4,1,1);
plot(tc(s1), xc(s1,1), 'b-', t0(s0), xc0(s0,1), 'b:'); hold on;
yline(x1inf, 'k--');
ylabel('x_1 = \theta (rad)'); grid on;
legend('d_2 = 0.005', 'd_2 = 0 (comparison)', ...
    sprintf('momentum balance %.3f rad', x1inf), 'Location', 'east');
title(sprintf('u = -k x_3, k = %g V/A, x(0) = (0, 20, 0)', k));
subplot(4,1,2);
plot(tc(s1), xc(s1,2), 'b-', t0(s0), xc0(s0,2), 'b:');
ylabel('x_2 = \omega (rad/s)'); grid on;
subplot(4,1,3);
plot(tc(s1), xc(s1,3), 'b-', t0(s0), xc0(s0,3), 'b:');
ylabel('x_3 = i_a (A)'); grid on;
subplot(4,1,4);
semilogy(tc(s1), Sc(s1), 'b-', tc(s1), Sc(1)*exp(-rateS*tc(s1)), 'k--');
ylabel('S(x) (J)'); xlabel('t (s)'); grid on; ylim([1e-8 10]); yticks(10.^(-8:2:0));
set(gca, 'YMinorGrid', 'off');
legend('S(x(t))', sprintf('S(x_0) e^{-%g t}', rateS), 'Location', 'northeast');
exportgraphics(f4, fullfile(imgDir, 'part1_current_feedback_states.png'), 'Resolution', 200);

close all;
fprintf('\nFigures written to %s\n', imgDir);
