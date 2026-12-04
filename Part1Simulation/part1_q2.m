% Lab 3, Part I, Exercise 2 (optional): feedback linearisation of the speed.
% y = x2, law u = Ra x3 + Ke x2 + (La/KT)(J v + (d1 + 2 d2|x2|) x2dot),
% x2dot = (KT x3 - d1 x2 - d2 x2|x2|)/J.
% (i)  Symbolic check that y'' = v.
% (ii) Speed step with the FBL law, nominal vs. mismatched controller
%      parameters. Figure -> ../report/images/part1_fbl_check.png

here   = fileparts(mfilename('fullpath'));
imgDir = fullfile(here, '..', 'report', 'images');

%% (i) Symbolic check (Symbolic Math Toolbox)
syms x1 x2 x3 v real
syms J KT Ke Ra La d1 d2 positive
f2 = (KT*x3 - d1*x2 - d2*x2*abs(x2))/J;          % x2dot
u  = Ra*x3 + Ke*x2 + La/KT*(J*v + (d1 + 2*d2*abs(x2))*f2);
f  = [x2; f2; (-Ra*x3 - Ke*x2 + u)/La];          % closed-loop xdot
yddot = jacobian(f2, [x1 x2 x3]) * f;            % y'' = (d f2/dx) xdot
dAbs  = simplify(diff(x2*abs(x2), x2) - 2*abs(x2));
res   = simplify(yddot - v);
fprintf('d/dx2 (x2|x2|) - 2|x2|   simplifies to: %s\n', char(dAbs));
fprintf('y'''' - v                  simplifies to: %s\n', char(res));
% Sign-by-sign check, independent of how |x2| is differentiated
for s = [-1 1]
    r = simplify(subs(yddot - v, abs(x2), s*x2));
    r = simplify(subs(r, sign(x2), s));
    fprintf('with |x2| = %+d*x2: y'''' - v = %s\n', s, char(r));
end

%% (ii) Speed step with nominal and mismatched controller parameters
P = struct('J',0.01,'KT',0.2,'Ke',0.2,'Ra',2.0,'La',0.05,'d1',0.01,'d2',0.005);
yr = 10;                        % rad/s, step at t = 0 from rest
k0 = 100; k1 = 20;              % v = k0 (yr - y) - k1 y', poles s = -10 (double)
cases = {'nominal',            1.0, 1.0
         'd_2 +30 %',          1.0, 1.3
         'R_a +10 %',          1.1, 1.0
         'R_a -10 %',          0.9, 1.0};
tEnd = 3;
opts = odeset('RelTol', 1e-9, 'AbsTol', 1e-11, 'MaxStep', 1e-3);
res2 = struct('t', {}, 'x', {}, 'u', {});
fprintf('\nFBL speed step 0 -> %g rad/s, k0 = %g, k1 = %g (poles at -10, -10)\n', yr, k0, k1);
for c = 1:size(cases, 1)
    C = P; C.Ra = P.Ra*cases{c,2}; C.d2 = P.d2*cases{c,3};
    [t, x] = ode45(@(t, x) plantFBL(x, P, C, yr, k0, k1), [0 tEnd], [0; 0; 0], opts);
    uu = zeros(size(t));
    for n = 1:numel(t), uu(n) = fblLaw(x(n,:)', C, yr, k0, k1); end
    res2(c).t = t; res2(c).x = x; res2(c).u = uu;
    fprintf('%-10s: x2(%g s) = %.4f rad/s, x3 = %.4f A, max|u| = %.3f V, x1(%g s) = %.2f rad\n', ...
        cases{c,1}, tEnd, x(end,2), x(end,3), max(abs(uu)), tEnd, x(end,1));
end
% Steady state with an Ra error only (eps = relative error):
% eps Ra d2 y^2 + (eps Ra d1 - La J k0) y + La J k0 yr = 0
for e = [0.1 -0.1 0.3]
    p = [e*P.Ra*P.d2, e*P.Ra*P.d1 - P.La*P.J*k0, P.La*P.J*k0*yr];
    r = roots(p); r = r(abs(imag(r)) < 1e-12 & real(r) > 0);
    if isempty(r)
        fprintf('Ra %+3.0f %%: no equilibrium (speed runs away)\n', 100*e);
    else
        fprintf('Ra %+3.0f %%: equilibrium speed %.4f rad/s\n', 100*e, min(r));
    end
end
fprintf('voltage per rad/s of speed error: La J k0/KT = %.3f V\n', P.La*P.J*k0/P.KT);

%% Figure
set(groot, 'defaultAxesFontSize', 11, 'defaultLineLineWidth', 1.3, ...
    'defaultFigureColor', 'w');
fig = figure('Position', [100 100 760 600], 'Visible', 'off');
try, theme(fig, 'light'); catch, end    % R2025a+ only
col = [0 0 0; 0.85 0.33 0.10; 0 0.45 0.74; 0.47 0.67 0.19];
tr = linspace(0, tEnd, 600);
subplot(3,1,1); hold on;
plot(tr, yr*(1 - (1 + 10*tr).*exp(-10*tr)), 'k:', 'LineWidth', 2);
for c = 1:size(cases,1), plot(res2(c).t, res2(c).x(:,2), 'Color', col(c,:)); end
ylabel('y = x_2 (rad/s)'); grid on; box on;
title(sprintf('FBL speed step to %g rad/s: nominal vs. mismatched controller', yr));
subplot(3,1,2); hold on;
for c = 1:size(cases,1), plot(res2(c).t, res2(c).x(:,3), 'Color', col(c,:)); end
ylabel('x_3 = i_a (A)'); grid on; box on;
subplot(3,1,3); hold on;
for c = 1:size(cases,1), plot(res2(c).t, res2(c).u, 'Color', col(c,:)); end
plot(NaN, NaN, 'k:', 'LineWidth', 2);   % legend entry for the ideal response
ylabel('u (V)'); xlabel('t (s)'); grid on; box on; ylim([0 26]);
legend([cases(:,1)', {'ideal y'''' = v (top)'}], 'Location', 'northeast', 'NumColumns', 3);
exportgraphics(fig, fullfile(imgDir, 'part1_fbl_check.png'), 'Resolution', 200);
close(fig);

%% Local functions
function dx = plantFBL(x, P, C, yr, k0, k1)
% true plant (parameters P) driven by the FBL law (parameters C)
u = fblLaw(x, C, yr, k0, k1);
dx = [x(2);
      (P.KT*x(3) - P.d1*x(2) - P.d2*x(2)*abs(x(2)))/P.J;
      (-P.Ra*x(3) - P.Ke*x(2) + u)/P.La];
end

function u = fblLaw(x, C, yr, k0, k1)
% feedback linearising law of Exercise 2, using the controller's model C
yd = (C.KT*x(3) - C.d1*x(2) - C.d2*x(2)*abs(x(2)))/C.J;   % model x2dot
v  = k0*(yr - x(2)) - k1*yd;
u  = C.Ra*x(3) + C.Ke*x(2) + C.La/C.KT*(C.J*v + (C.d1 + 2*C.d2*abs(x(2)))*yd);
end
