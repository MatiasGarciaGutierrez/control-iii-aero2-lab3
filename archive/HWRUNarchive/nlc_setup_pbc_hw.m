%NLC_SETUP_PBC_HW  Workspace for the AERO 2 QUARC model with the passivity-based
%   controller of Lab 3, Part II (PD + gravity compensation, Exercises 4-6).
%
%   Run this script BEFORE building / connecting the real-device model
%   (lin_feedback_Lars_Matias.slx with the one-line change in "MATLAB Function";
%   see hardware/README.md). Change only the "STAGE SELECTION" block.
%
%   Block names of the real-device model (checked in the .slx wiring):
%     Subsystem2 = yaw   outer loop (ref U_v, angle psi)   -> v1 -> Upsilon_psi
%     Subsystem3 = pitch outer loop (ref U_h, angle theta) -> v2 -> Upsilon_theta
%     v = Kp*(ref-q) + Kd*d/dt(ref-q) + Ki*int(ref-q) = -Kp*e - Kd*de - Ki*int(e)
%     with e = q - q_ref, so with Ki = 0 the outer loops output exactly the
%     torque  -Kp e - Kd de  of Exercise 4(a). Kp, Kd, Ki are read from this
%     workspace (same value for both axes).
%   (In the simulation model the names are swapped: Subsystem3 = yaw.)
%
%   MATLAB R2021a compatible (laboratory machines).

%% ---------------- STAGE SELECTION (edit here) ----------------------------
stage    = 1;    % 1: damping injection only (Kp = 0, Ki = 0, zero references)
                 % 2: PD + gravity, small smooth steps, one axis at a time
                 % 3: PD + gravity, full 60 s reference profile of nlc_setup.m
                 % 4: FBL baseline gains of nlc_setup.m -> ONLY with the
                 %    ORIGINAL (unmodified) MATLAB Function block (optional
                 %    experimental comparison at the end of Exercise 6)
Kd_scale = 1;    % stage 1: start at 0.25, then 0.5, then 1
                 % optional Ex. 5(a): 4  (16 and 64 saturate the motors
                 % already in simulation; do not run them without asking)
step_amp = 0.1;  % stage 2: step amplitude [rad] (0.1 rad = 5.7 deg ~ 10 V peak)
step_Tr  = 1.0;  % stage 2: time constant of the smooth step [s];
                 % 0 = hard step (the outer loop differentiates the error,
                 % so a hard step gives a one-sample torque spike)
motor_gains = 'course'; % 'course': I-P gains of nlc_setup.m ("kept as they are")
                        % 'lab2'  : 0.8 / 10 / 0.5, the values that ran on the
                        %           device in Lab 2 (nlc_setup_solucion.m)

%% ---------------- fixed parameters --------------------------------------
Ts   = 0.002;    % sampling period [s] = fixed step of the active configuration
tmax = 60;       % run length [s] (stages 1-2 shorten it)
meas_on = 1;     % only used by the simulation model

% simplified-model parameters (handout table)
Jph = 0.6407;  jph = 0.01;  Jth = 0.7164;
Dph = 0;  Dth = 0;  Cor = Jph - jph;
L = 0.167;  G = 0.0254;  kF = 2.5526e-05;  kT = 4.2487e-06;

% rotor-speed I-P loops with anti-windup (blocks IP_m / IP_t, unchanged)
switch motor_gains
    case 'course'
        kp_PI_motor = 0.499523;  ki_PI_motor = 9.32333;  kw_PI_motor = 2;
    case 'lab2'
        kp_PI_motor = 0.8;       ki_PI_motor = 10;       kw_PI_motor = 0.5;
    otherwise
        error('motor_gains must be ''course'' or ''lab2''.');
end
w_tau = 5;   % NOT used: neither model contains an "LPF tau" block

%% ---------------- PD + gravity gains, Exercise 4(b) ---------------------
% Linearisation at x = 0, per axis:  J_i*dde + kd*de + kp*e = 0
% critically damped (zeta = 1), ts(2%) ~ 5.83/wn = 3 s
%   -> kp = J*wn^2,  kd = 2*J*wn
wn    = 5.83/3;              % 1.943 rad/s
Jbar  = (Jph + Jth)/2;       % one pair for both axes (J_phi ~ J_theta): 0.6786
Kp_pd = Jbar*wn^2;           % 2.5626 N*m/rad
Kd_pd = 2*Jbar*wn;           % 2.6373 N*m*s/rad
% exact per-axis values, for the record: yaw 2.4196 / 2.4902, pitch 2.7055 / 2.7844

%% ---------------- gains and references per stage ------------------------
sstep = @(t,t0,A,T) A*(1 - (1 + (t-t0)/T).*exp(-(t-t0)/T)).*(t>=t0); % smooth step
hstep = @(t,t0,A)   A*(t>=t0);                                       % hard step
switch stage
    case 1   % damping injection alone: Upsilon = g(q) - Kd*dq
        tmax = 30;
        Kp = 0;  Kd = Kd_scale*Kd_pd;  Ki = 0;
        t_ref = (0:Ts:tmax)';
        U_v = timeseries(zeros(size(t_ref)), t_ref);
        U_h = timeseries(zeros(size(t_ref)), t_ref);
    case 2   % PD + gravity, small steps: yaw first, pitch 5 s later
        tmax = 36;
        Kp = Kp_pd;  Kd = Kd_scale*Kd_pd;  Ki = 0;
        t_ref = (0:Ts:tmax)';
        if step_Tr > 0
            st = @(t0,A) sstep(t_ref,t0,A,step_Tr);
        else
            st = @(t0,A) hstep(t_ref,t0,A);
        end
        yaw_ref   = st(2,step_amp) + st(12,-2*step_amp) + st(22,step_amp); % 0 +A -A 0
        pitch_ref = st(7,step_amp) + st(17,-2*step_amp) + st(27,step_amp);
        U_v = timeseries(yaw_ref,   t_ref);
        U_h = timeseries(pitch_ref, t_ref);
    case {3,4}   % full reference profile of nlc_setup.m
        tmax = 60;
        if stage == 3
            Kp = Kp_pd;  Kd = Kd_scale*Kd_pd;  Ki = 0;
        else
            p_out = 1.2;                                   % FBL outer PID
            Kd = 3*p_out;  Kp = 3*p_out^2;  Ki = p_out^3;  % triple pole at -1.2
        end
        t_ref = (0:Ts:tmax)';
        Tr = 2.5;
        yaw_ref   = sstep(t_ref,5,0.5,Tr) + sstep(t_ref,25,-1.0,Tr) + sstep(t_ref,40,0.5,Tr);
        pitch_ref = sstep(t_ref,2,0.3,Tr) + sstep(t_ref,15,-0.5,Tr) + sstep(t_ref,32,0.4,Tr) ...
                  + 0.1*sin(2*pi*0.05*(t_ref-45)).*sstep(t_ref,45,1,Tr);
        U_v = timeseries(2*yaw_ref,   t_ref);   % yaw   reference psi   [rad]
        U_h = timeseries(2*pitch_ref, t_ref);   % pitch reference theta [rad]
    otherwise
        error('stage must be 1, 2, 3 or 4.');
end
clear t_ref yaw_ref pitch_ref st Tr sstep hstep

%% ---------------- run summary ------------------------------------------
log_tag = sprintf('stage%d_Kp%.3g_Kd%.3g_Ki%.3g_%s', stage, Kp, Kd, Ki, motor_gains);
names = {'damping injection only','PD + gravity, small steps', ...
         'PD + gravity, full profile','FBL baseline (original block!)'};
fprintf('\n=== %s ===\n', names{stage});
fprintf('Kp = %.4f  Kd = %.4f  Ki = %.4f   (Kd_scale = %g)\n', Kp, Kd, Ki, Kd_scale);
fprintf('speed loops (%s): kp = %.4f  ki = %.4f  kw = %.2f\n', ...
        motor_gains, kp_PI_motor, ki_PI_motor, kw_PI_motor);
fprintf('Ts = %g s, tmax = %g s, max |yaw ref| = %.2f rad, max |pitch ref| = %.2f rad\n', ...
        Ts, tmax, max(abs(U_v.Data)), max(abs(U_h.Data)));
if Kp > 0 && stage < 4
    for ax = {'yaw', Jph; 'pitch', Jth}'
        J = ax{2};
        fprintf('  %-5s linearised: wn = %.2f rad/s, zeta = %.3f, ts ~ %.1f s\n', ...
                ax{1}, sqrt(Kp/J), Kd/(2*sqrt(Kp*J)), 5.83/sqrt(Kp/J));
    end
end
switch stage
    case 1
        fprintf(['Check: push the arm gently by hand. It must RESIST the motion\n' ...
                 '(viscous feel) and never accelerate away. Yaw does not return\n' ...
                 '(Kp = 0, no spring): expected. Pitch should feel weightless.\n']);
    case 4
        fprintf('REMINDER: stage 4 needs the ORIGINAL feedback-linearising block.\n');
    otherwise
        fprintf('REMINDER: MATLAB Function must compute  tau = Gamma_inv*(v+Grav).\n');
end
fprintf('log tag: %s   -> run save_run after the experiment\n\n', log_tag);
clear names ax J
