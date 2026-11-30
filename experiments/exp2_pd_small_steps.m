%% EXP2  Ex. 6(a) stage 2: PD + gravity compensation, reference profile scaled down
%
%  CHANGE:  Kp = 2.5626, Kd = 2.6373, Ki = 0 (Ex. 4 gains).  Profile at 20 %, then 50 %.
%  DO:      Start with the arm hanging still at zero.  Let the whole 60 s profile play.
%  SEE:     scope "Position (rad)": blue follows yellow with no overshoot (zeta = 1), settles in
%           about 3 s after each step.  Errors scale with the amplitude: peak error at a step is
%           about J*qddot*/Kp, so the 50 % run has 2.5 x the error of the 20 % run.
%           scope "Motor Speeds (rads/s)": smooth, well below 400 rad/s.
%  STOP IF: overshoot or oscillation on a step (gain or sign problem), a rotor speed flat near
%           400 rad/s for more than 2 s (saturation), or the pitch runs away upward/downward
%           (gravity term with the wrong sign or wrong G).
%  SIM:     two runs, 20 % and 50 %.

MODE = 'sim';               % 'sim' here, 'hw' on the lab PC
RATE = 'lpf2';  WN = 10;    % rate signal of the Kd term: 'asis' | 'lpf2' (see exp6)
SCALES = [0.2 0.5];

here = fileparts(mfilename('fullpath')); cd(fileparts(here)); addpath(fullfile(here, 'lib'));
nlc_setup
wn_cl = 5.83/3;
Kp = 0.5*(Jph+Jth)*wn_cl^2;      % 2.5626 N*m/rad
Kd = 2*0.5*(Jph+Jth)*wn_cl;      % 2.6373 N*m*s/rad
Ki = 0;
Uv0 = U_v;  Uh0 = U_h;           % the full profile of nlc_setup
U_v.Data = SCALES(1)*Uv0.Data;  U_h.Data = SCALES(1)*Uh0.Data;

S = exp_prepare('exp2_pd_small_steps', 'mode', MODE, 'rate', RATE, 'wn', WN);

if strcmp(MODE, 'sim')
    runs = [];
    for k = 1:numel(SCALES)
        U_v.Data = SCALES(k)*Uv0.Data;  U_h.Data = SCALES(k)*Uh0.Data;
        runs = [runs, exp_run(S, sprintf('profile x %.1f', SCALES(k)))]; %#ok<AGROW>
    end
    fprintf('  error ratio 50 %%/20 %%: yaw %.2f, pitch %.2f (linear = 2.5)\n', ...
            runs(2).peak_e(1)/runs(1).peak_e(1), runs(2).peak_e(2)/runs(1).peak_e(2));
    f = exp_plot(runs, 'exp2: PD + gravity, profile at 20 % and 50 %');
    exp_save(S, runs, f);
else
    fprintf(['\n  RUN A: profile x %.1f is in U_v/U_h now.  Build, Start, let 60 s play, Stop.  exp_save(S)\n' ...
             '  RUN B: type   U_v.Data = %.1f*Uv0.Data; U_h.Data = %.1f*Uh0.Data;   Ctrl+D, Start.  exp_save(S)\n' ...
             '  Only when both look like the expected figure: exp3_full_profile.\n'], SCALES(1), SCALES(2), SCALES(2));
end
