%% EXP7  Extra, not required by 6(a): a faster, larger sine on both axes ("wilder" reference)
%
%  WHY:     6(a) only asks for damping, small steps and the full profile.  This test pushes the
%           controller harder and answers the optional question (PBC vs FBL: when is each better?).
%  CHANGE:  only U_v / U_h.  Gains stay the Ex. 4 design (Kp 2.5626, Kd 2.6373, Ki 0).
%           Both axes follow  A*sin(2*pi*f*(t-2)), faded in smoothly over ~5 s (no jump in d(ref)/dt).
%  THEORY:  outer loop v = Kp (r - q) + Kd (dr/dt - F(s) dq/dt), F = rate filter (F = 1 for 'asis').
%           Error per unit reference:  E/R = (Kd s (1-F) - J s^2) / (J s^2 + Kd s F + Kp).
%           With F = 1 this is Ex. 4(d): |E| = A J w^2 / |Kp - J w^2 + j Kd w|, growing like f^2.
%           With the filter, 1-F ~ 2 zeta s / w_f at low frequency: the lagging measured rate acts as
%           acceleration feedforward of 2 zeta Kd / w_f = 0.42 against J ~ 0.68, so the error drops to
%           about 35-45 %.  Per axis; both axes moving at once adds a little coupling.
%           Closed-loop natural frequency 1.94 rad/s = 0.31 Hz: above that the arm lags behind.
%  DO:      only after exp3 ran clean and with the professor's agreement.  Start at F_HW = 0.2 Hz.
%  STOP IF: a rotor speed flat near 400 rad/s (24 V) for more than 2 s, pitch beyond 0.6 rad,
%           or the arm hits a mechanical stop.

MODE  = 'sim';               % 'sim' here, 'hw' on the lab PC
RATE  = 'lpf2';  WN = 10;    % Kd term fed by the QUARC rate filter (see exp6)
FREQS = [0.1 0.2 0.3 0.5];   % Hz, simulation sweep
F_HW  = 0.2;                 % Hz, the one to run on the rig
A_YAW = 0.5;  A_PITCH = 0.3; % rad, amplitudes (pitch kept well inside |theta| < pi/2)
TMAX  = 40;                  % s

here = fileparts(mfilename('fullpath')); cd(fileparts(here)); addpath(fullfile(here, 'lib'));

% reference builder: sine faded in with the same smooth ramp as nlc_setup's steps (Tr = 2.5 s)
t   = (0:0.002:TMAX)';
env = (1 - (1 + (t-2)/2.5).*exp(-(t-2)/2.5)).*(t >= 2);
mk  = @(A, f) timeseries(A*sin(2*pi*f*(t-2)).*env, t);

% ---- PD + gravity -----------------------------------------------------------------------
nlc_setup
wn_cl = 5.83/3;
Kp = 0.5*(Jph+Jth)*wn_cl^2;      % 2.5626 N*m/rad
Kd = 2*0.5*(Jph+Jth)*wn_cl;      % 2.6373 N*m*s/rad
Ki = 0;
tmax = TMAX;
U_v = mk(A_YAW, F_HW);  U_h = mk(A_PITCH, F_HW);

S = exp_prepare('exp7_fast_sine', 'mode', MODE, 'rate', RATE, 'wn', WN);
if ~strcmp(MODE, 'sim')
    fprintf('\n  Sine %.2f Hz, yaw %.2f rad, pitch %.2f rad, %g s.  Ctrl+S, Build, Start, Stop, exp_save(S).\n', ...
            F_HW, A_YAW, A_PITCH, TMAX);
    return
end

KpPD = Kp;  KdPD = Kd;            % kept for the theory column (nlc_setup below resets Kp/Kd)
pd = [];
for f = FREQS
    U_v = mk(A_YAW, f);  U_h = mk(A_PITCH, f);
    pd = [pd, exp_run(S, sprintf('PD + gravity, %.1f Hz', f))]; %#ok<AGROW>
end

% ---- feedback linearisation, same references (optional comparison) --------------------
nlc_setup                        % FBL gains as on disk (p_out = 1.2)
tmax = TMAX;
S = exp_prepare('exp7_fast_sine', 'law', 'fbl', 'rate', RATE, 'wn', WN);
fbl = [];
for f = FREQS
    U_v = mk(A_YAW, f);  U_h = mk(A_PITCH, f);
    fbl = [fbl, exp_run(S, sprintf('FBL, %.1f Hz', f))]; %#ok<AGROW>
end

% ---- steady-state error amplitude (last 15 s) vs theory --------------------------------
ss = @(R) max(abs(R.e(R.t > TMAX-15, :)));
fprintf('\n  steady-state error amplitude [rad]            yaw: PD   FBL  theory | pitch: PD   FBL  theory | |V|max PD / FBL\n');
for k = 1:numel(FREQS)
    sj = 1i*2*pi*FREQS(k);
    if strcmp(RATE, 'lpf2'), F = WN^2/(sj^2 + 2*0.8*WN*sj + WN^2); else, F = 1; end
    th = @(A, J) A*abs(KdPD*sj*(1-F) - J*sj^2)/abs(J*sj^2 + KdPD*sj*F + KpPD);
    a = ss(pd(k)); b = ss(fbl(k));
    fprintf('  %.1f Hz                                      %6.3f %6.3f %6.3f |      %6.3f %6.3f %6.3f |  %4.1f / %4.1f V\n', ...
            FREQS(k), a(1), b(1), th(A_YAW, Jph), a(2), b(2), th(A_PITCH, Jth), max(pd(k).Vpeak), max(fbl(k).Vpeak));
end
Kp = KpPD;  Kd = KdPD;  Ki = 0;  %#ok<NASGU> restore PD gains in the workspace for exp_save

k = find(FREQS == F_HW, 1);
f1 = exp_plot([pd(k) fbl(k)], sprintf('exp7: sine %.1f Hz, PD + gravity vs FBL', F_HW));
f2 = exp_plot(pd, 'exp7: PD + gravity, tracking error at 0.1 / 0.2 / 0.3 / 0.5 Hz', 'errors', true);
exp_save(S, [pd fbl], [f1 f2]);
