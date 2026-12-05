%EX3_SYMBOLIC_CHECK  Symbolic and numeric checks behind Exercises 3, 4(a), 4(b), 4(d), 5(b).
%   Symbolic Math Toolbox. Prints every check and every number used in Part2-1.tex.
%   Run from anywhere:  run('Part2Simulation/ex3_symbolic_check.m')

clear; clc;
syms psi th dpsi dth ddpsi ddth real                 % q, dq, ddq
syms psis ths dpsis dths ddpsis ddths real           % q*, dq*, ddq*  (reference)
syms Jph jph Jth G L kf kt positive
syms kpp kpt kdp kdt positive                        % Kp = diag(kpp,kpt), Kd = diag(kdp,kdt)
syms xi1 xi2 real

q   = [psi; th];   dq = [dpsi; dth];   ddq = [ddpsi; ddth];
qs  = [psis; ths]; dqs = [dpsis; dths]; ddqs = [ddpsis; ddths];
M   = [Jph*cos(th)^2 + jph*sin(th)^2, 0; 0, Jth];
cq  = [-sin(2*th)*(Jph-jph)*dpsi*dth; 1/2*(Jph-jph)*sin(2*th)*dpsi^2];
gq  = [0; G*sin(th)];
U   = G*(1 - cos(th));
C   = (Jph-jph)*sin(2*th)*[-1/2*dth, -1/2*dpsi; 1/2*dpsi, 0];   % C(q, edot), edot = dq
Kp  = diag([kpp kpt]);  Kd = diag([kdp kdt]);
ok  = @(x) isAlways(simplify(x) == 0);
fprintf('=== Exercise 3(a)\n');
fprintf('C*edot - c_q = 0                : %d\n', all(ok(C*dq - cq)));
Mdot = sum(cat(3, diff(M, psi)*dpsi, diff(M, th)*dth), 3);    % dM/dt = dM/dq * dq
disp('Mdot ='); disp(simplify(Mdot));
N = simplify(Mdot - 2*C);
disp('Mdot - 2C ='); disp(N);
fprintf('(Mdot-2C)^T = -(Mdot-2C)        : %d\n', all(all(ok(N.' + N))));
fprintf('xi^T (Mdot-2C) xi = 0           : %d\n', ok([xi1 xi2]*N*[xi1; xi2]));
fprintf('grad U - g_q = 0                : %d\n', all(ok([diff(U, psi); diff(U, th)] - gq)));

fprintf('\n=== Exercise 3(b)  (constant q*, Upsilon = g - Kp e + u)\n');
syms u1 u2 real
u   = [u1; u2];
e   = q - qs;  de = dq;                           % constant reference
S   = 1/2*de.'*M*de + 1/2*e.'*Kp*e;
ddq_cl = M \ (gq - Kp*e + u - cq - gq);           % M ddq + c_q + g = Upsilon
Sdot = jacobian(S, [q; dq])*[dq; ddq_cl];
fprintf('Sdot - edot^T u = 0             : %d\n', ok(Sdot - de.'*u));
fprintf('S(0) with e = edot = 0          : %s\n', char(subs(S, [dpsi dth psi th], [0 0 psis ths])));

fprintf('\n=== Exercise 4(a)\n');
Gam = [cos(th) 0; 0 1]*[-kt L*kf; L*kf kt];
fprintf('det Gamma = %s\n', char(simplify(det(Gam))));
Gi  = 1/(kt^2 + L^2*kf^2)*[-kt L*kf; L*kf kt]*[1/cos(th) 0; 0 1];
fprintf('Gamma_inv*Gamma = I             : %d\n', all(all(ok(Gi*Gam - eye(2)))));
ddq_pd = M \ (gq - Kp*e - Kd*de - cq - gq);
Sdot_pd = jacobian(S, [q; dq])*[dq; ddq_pd];
fprintf('Sdot + edot^T Kd edot = 0       : %d\n', ok(Sdot_pd + de.'*Kd*de));

fprintf('\n=== Exercise 4(d)  (moving reference q*(t), Upsilon = g - Kp e - Kd edot)\n');
e   = q - qs;  de = dq - dqs;
S   = 1/2*de.'*M*de + 1/2*e.'*Kp*e;                 % S(q, dq, q*, dq*)
ddq_cl = M \ (gq - Kp*e - Kd*de - cq - gq);
Sdot = jacobian(S, [q; dq; qs; dqs])*[dq; ddq_cl; dqs; ddqs];   % chain rule in t
Cq  = (Jph-jph)*sin(2*th)*[-1/2*dth, -1/2*dpsi; 1/2*dpsi, 0];   % C(q, dq), actual rate
target = -de.'*Kd*de - de.'*(M*ddqs + Cq*dqs);
fprintf('Sdot = -edot^T Kd edot - edot^T (M ddq* + C(q,dq) dq*) : %d\n', ok(Sdot - target));

fprintf('\n=== Exercise 5(b)  integral action, Upsilon = g - Kp e - Kd edot - Ki z, zdot = e\n');
syms ki1 ki2 z1 z2 real
Ki  = diag([ki1 ki2]);  z = [z1; z2];
e   = q - qs;  de = dq;
S   = 1/2*de.'*M*de + 1/2*e.'*Kp*e;
ddq_cl = M \ (gq - Kp*e - Kd*de - Ki*z - cq - gq);
Sdot = jacobian(S, [q; dq])*[dq; ddq_cl];
fprintf('Sdot = -edot^T Kd edot - edot^T Ki z : %d\n', ok(Sdot - (-de.'*Kd*de - de.'*Ki*z)));
W   = S + e.'*Ki*z;                                % "simple fix": add the cross term
Wdot = jacobian(W, [q; dq; z])*[dq; ddq_cl; e];
fprintf('W = S + e^T Ki z: Wdot = -edot^T Kd edot + e^T Ki e : %d\n', ok(Wdot - (-de.'*Kd*de + e.'*Ki*e)));

%% numbers
P = struct('Jph', 0.6407, 'jph', 0.01, 'Jth', 0.7164, 'G', 0.0254, 'L', 0.167, 'kf', 2.5526e-5, 'kt', 4.2487e-6);
fprintf('\n=== numbers\n');
fprintf('kt^2 + L^2 kf^2 = %.4e\n', P.kt^2 + P.L^2*P.kf^2);
wn   = 5.83/3;
Jbar = (P.Jph + P.Jth)/2;
fprintf('wn = %.4f rad/s, Jbar = %.5f kg m^2\n', wn, Jbar);
fprintf('per axis (theta* = 0):  yaw   kp = %.4f  kd = %.4f\n', P.Jph*wn^2, 2*P.Jph*wn);
fprintf('                        pitch kp = %.4f  kd = %.4f\n', P.Jth*wn^2, 2*P.Jth*wn);
Kp0 = Jbar*wn^2;  Kd0 = 2*Jbar*wn;
fprintf('single pair:  Kp = %.4f  Kd = %.4f\n', Kp0, Kd0);
mlist = {'yaw, theta*=0', P.Jph; 'pitch', P.Jth; ...
         'yaw, theta*=0.6', P.Jph*cos(0.6)^2 + P.jph*sin(0.6)^2};
for k = 1:size(mlist, 1)
    m = mlist{k, 2};
    w = sqrt(Kp0/m);  z = Kd0/(2*sqrt(Kp0*m));
    si = stepinfo(tf(Kp0, [m Kd0 Kp0]), 'SettlingTimeThreshold', 0.02);
    fprintf('  %-16s m = %.4f  wn = %.4f  zeta = %.4f  ts(2%%) = %.3f s  overshoot = %.2f %%  poles %s\n', ...
            mlist{k, 1}, m, w, z, si.SettlingTime, si.Overshoot, mat2str(roots([m Kd0 Kp0]).', 4));
end
si = stepinfo(tf(1, [1 2 1]), 'SettlingTimeThreshold', 0.02);
fprintf('  critical damping check: wn*ts = %.3f\n', si.SettlingTime);
fprintf('  singular-free sublevel bound c* = 0.5*Kp*(pi/2)^2 = %.3f (theta* = 0)\n', 0.5*Kp0*(pi/2)^2);

fprintf('\n=== 5(b) one-axis linear check  m s^3 + kd s^2 + kp s + ki\n');
G3 = {'last lab Kp=2.5 Kd=2 Ki=1', 2.5, 2, 1; 'device  Kp=2.5626 Kd=2.6373 Ki=1', Kp0, Kd0, 1};
for g = 1:size(G3, 1)
    for k = 1:2
        m = mlist{k, 2};  kp = G3{g, 2};  kd = G3{g, 3};  ki = G3{g, 4};
        p = roots([m kd kp ki]);
        si = stepinfo(tf([kd kp ki], [m kd kp ki]), 'SettlingTimeThreshold', 0.02);  % ref -> q with Kd on d(ref)/dt
        fprintf('  %-34s %-6s kd*kp = %.3f  m*ki = %.3f  ki_max = %.3f  poles %s  ts = %.2f s  OS = %.1f %%\n', ...
                G3{g, 1}, mlist{k, 1}(1:min(5, end)), kd*kp, m*ki, kd*kp/m, mat2str(p.', 3), si.SettlingTime, si.Overshoot);
    end
end

fprintf('\n=== 4(d) size of the forcing term on the course profile\n');
Ts = 0.002;  t = (0:Ts:60)';
sstep = @(t,t0,A,T) A*(1 - (1 + (t-t0)/T).*exp(-(t-t0)/T)).*(t>=t0);
Tr = 2.5;
yr = 2*(sstep(t,5,0.5,Tr) + sstep(t,25,-1.0,Tr) + sstep(t,40,0.5,Tr));
pr = 2*(sstep(t,2,0.3,Tr) + sstep(t,15,-0.5,Tr) + sstep(t,32,0.4,Tr) + 0.1*sin(2*pi*0.05*(t-45)).*sstep(t,45,1,Tr));
dyr = gradient(yr, Ts);  dpr = gradient(pr, Ts);  ddyr = gradient(dyr, Ts);  ddpr = gradient(dpr, Ts);
fprintf('  max |dq*|  yaw %.3f rad/s  pitch %.3f rad/s\n', max(abs(dyr)), max(abs(dpr)));
fprintf('  max |ddq*| yaw %.3f rad/s^2 pitch %.3f rad/s^2\n', max(abs(ddyr)), max(abs(ddpr)));
fprintf('  max |theta*| = %.3f rad\n', max(abs(pr)));
fprintf('  quasi-static error m*|ddq*|/kp: yaw %.4f rad  pitch %.4f rad\n', P.Jph*max(abs(ddyr))/Kp0, P.Jth*max(abs(ddpr))/Kp0);

fprintf('\n=== 5(a) numbers\n');
cnt = [2*pi/4096, 2*pi/2048];                      % encoder resolution yaw, pitch (quantizer of the plant block)
Tsm = 0.002;
fprintf('  encoder count yaw %.3e rad, pitch %.3e rad; one count per sample = %.3f / %.3f rad/s\n', cnt, cnt/Tsm);
fac = [1 4 16 64];
for k = 1:numel(fac)
    fprintf('  Kd x %2d = %7.3f: one-count rate jump x Kd = %6.2f / %6.2f N m; poles yaw %s  pitch %s\n', fac(k), fac(k)*Kd0, ...
            fac(k)*Kd0*cnt/Tsm, mat2str(roots([P.Jph fac(k)*Kd0 Kp0]).', 4), mat2str(roots([P.Jth fac(k)*Kd0 Kp0]).', 4));
end
wmax = 96.532*24/5.78;
fprintf('  steady rotor speed at 24 V: %.1f rad/s, tau_max = %.4g rad^2/s^2\n', wmax, wmax^2);
fprintf('  max pitch torque (both rotors at 24 V): %.3f N m;  G = %.4f N m\n', (P.L*P.kf + P.kt)*wmax^2, P.G);
kpm = 0.8;  kim = 10;
fprintf('  motor open-loop pole -5.78 rad/s (tau = %.3f s); IP speed loop  s^2 + %.2f s + %.1f: poles %s\n', ...
        1/5.78, 5.78 + 96.532*kpm, 96.532*kim, mat2str(roots([1 5.78+96.532*kpm 96.532*kim]).', 4));

fprintf('\n=== 4(c)/4(d) linear error response to the reference acceleration, e/ddq*\n');
% PD + gravity:  m e'' + kd e' + kp e = -m ddq*          ->  E/A = -m/(m s^2 + kd s + kp)
% FBL (outer PID on a double integrator): e''' + Kd e'' + Kp e' + Ki e = -dddq*  ->  E/A = -s/(s^3+Kd s^2+Kp s+Ki)
s = tf('s');
H = {'PD+g yaw',  -P.Jph/(P.Jph*s^2 + Kd0*s + Kp0); ...
     'PD+g pitch',-P.Jth/(P.Jth*s^2 + Kd0*s + Kp0); ...
     'FBL last lab (2.5/2/1)', -s/(s^3 + 2*s^2 + 2.5*s + 1); ...
     'FBL p_out=1.2', -s/(s^3 + 3.6*s^2 + 4.32*s + 1.728)};
for k = 1:size(H, 1)
    [pk, wpk] = getPeakGain(H{k, 2});
    fprintf('  %-24s DC gain %.4f s^2   peak |E/A| %.4f s^2 at %.3f rad/s\n', H{k, 1}, abs(dcgain(H{k, 2})), pk, wpk);
end
fprintf('  FBL last lab: wn = %.3f rad/s, zeta = %.3f (PD part only)\n', sqrt(2.5), 2/(2*sqrt(2.5)));
