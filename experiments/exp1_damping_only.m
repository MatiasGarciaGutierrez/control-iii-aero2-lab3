%% EXP1  Ex. 6(a) stage 1: damping injection alone  (first thing to run on the device)
%
%  CHANGE:  Kp = 0, Ki = 0, Kd = half of the design value, then the full value.  References 0.
%           Block line already  tau = Gamma_inv*(v+Grav)  (exp_prepare does it in memory).
%  DO:      Start, push the arm gently by hand in yaw, then in pitch, let go.
%  SEE:     scope "Position (rad)" (yellow = reference 0, blue = angle): the arm slows down and
%           STOPS where it is, no oscillation, no return to zero (Kp = 0 and gravity is exactly
%           compensated: the pitch "bowl" is a flat trough).  Travel after a push of qdot0 is
%           about J*qdot0/Kd (yaw: 0.6407*0.3/2.64 = 0.07 rad with full Kd, twice that with half).
%           scope "Motor Speeds (rads/s)": a short burst, back to the hover value.
%  STOP IF: the arm speeds up after a push (Kd sign wrong), a rotor speed sits flat near
%           400 rad/s (= 24 V) for more than 2 s, or the arm oscillates with growing amplitude.
%  SIM:     the pushes are emulated as initial rates (0.3 rad/s yaw, 0.25 rad/s pitch, t = 0 is
%           the moment you let go).  Two runs: Kd/2 and Kd.

MODE = 'sim';               % 'sim' here, 'hw' on the lab PC
RATE = 'lpf2';  WN = 10;    % rate signal of the Kd term: 'asis' (as the model is) | 'lpf2' (see exp6)
KD_FACTORS = [0.5 1];       % half, then full
PUSH = [0 0 0.3 0.25 0 0];  % sim only: initial [psi theta dpsi dtheta w_main w_tail]
TMAX = 20;                  % s, enough for a push to die out

here = fileparts(mfilename('fullpath')); cd(fileparts(here)); addpath(fullfile(here, 'lib'));
nlc_setup
wn_cl = 5.83/3;  Kd0 = 2*0.5*(Jph+Jth)*wn_cl;     % design Kd = 2.6373 N*m*s/rad (Ex. 4)
Kp = 0;  Ki = 0;  Kd = KD_FACTORS(1)*Kd0;
U_v.Data(:) = 0;  U_h.Data(:) = 0;                 % no reference: damping only
tmax = TMAX;

S = exp_prepare('exp1_damping_only', 'mode', MODE, 'rate', RATE, 'wn', WN, 'x0', PUSH);

if strcmp(MODE, 'sim')
    runs = [];
    for k = 1:numel(KD_FACTORS)
        Kd = KD_FACTORS(k)*Kd0;
        runs = [runs, exp_run(S, sprintf('Kd x %.1f = %.3f', KD_FACTORS(k), Kd))]; %#ok<AGROW>
    end
    for k = 1:numel(runs)
        fprintf('  %-22s travel after the push: yaw %.3f rad, pitch %.3f rad (theory J*qdot0/Kd: %.3f, %.3f)\n', ...
                runs(k).label, runs(k).q(end, 1), runs(k).q(end, 2), Jph*PUSH(3)/runs(k).gains(2), Jth*PUSH(4)/runs(k).gains(2));
    end
    f = exp_plot(runs, 'exp1: damping only (Kp = 0), push at t = 0');
    exp_save(S, runs, f);
else
    fprintf(['\n  RUN A: Kd = %.4f (half).  Start, push yaw, wait, push pitch, wait, Stop.  exp_save(S)\n' ...
             '  RUN B: type   Kd = %.4f   then Ctrl+D (update) or Build again; Start, same pushes.  exp_save(S)\n' ...
             '  Only when both are calm: exp2_pd_small_steps.\n'], KD_FACTORS(1)*Kd0, Kd0);
end
