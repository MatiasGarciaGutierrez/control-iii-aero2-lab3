%% EXP3  Ex. 6(a) stage 3: PD + gravity compensation on the full reference profile  (the deliverable)
%
%  CHANGE:  nothing beyond exp2: Kp = 2.5626, Kd = 2.6373, Ki = 0, the full U_v / U_h of nlc_setup.
%  DO:      Start with the arm still at zero, let the 60 s profile play, save.
%  SEE:     scope "Position (rad)": yaw steps of +1, -2, +1 rad (5, 25, 40 s), pitch steps of
%           +0.6, -1.0, +0.8 rad (2, 15, 32 s) and the slow 0.2 rad sine from 45 s, all followed
%           without overshoot; the sine without lag.  Simulation values (rate sensor as is):
%           RMS error 0.007 / 0.006 rad, peak 0.033 / 0.022 rad, |V| max about 12 V.
%           On the device expect a steady offset of up to a few hundredths of a rad on the
%           plateaus (friction dead band |e| <= f_c/Kp): measure it, report it, do not add Ki.
%  STOP IF: the same as exp2 (saturation, oscillation, pitch running away).

MODE = 'sim';               % 'sim' here, 'hw' on the lab PC
RATE = 'lpf2';  WN = 10;    % rate signal of the Kd term: 'asis' | 'lpf2' (see exp6)

here = fileparts(mfilename('fullpath')); cd(fileparts(here)); addpath(fullfile(here, 'lib'));
nlc_setup
wn_cl = 5.83/3;
Kp = 0.5*(Jph+Jth)*wn_cl^2;      % 2.5626 N*m/rad
Kd = 2*0.5*(Jph+Jth)*wn_cl;      % 2.6373 N*m*s/rad
Ki = 0;

S = exp_prepare('exp3_full_profile', 'mode', MODE, 'rate', RATE, 'wn', WN);

if strcmp(MODE, 'sim')
    R = exp_run(S, 'full profile');
    % moving-reference check of Ex. 5(b): pitch error on the sine (47-60 s) vs J w^2 A / Kp
    iw = R.t > 47;  wS = 2*pi*0.05;
    fprintf('  pitch error on the sine: %.4f rad  (theory J w^2 A/Kp = %.4f rad)\n', ...
            max(abs(R.e(iw, 2))), Jth*wS^2*0.2/Kp);
    f = exp_plot(R, 'exp3: PD + gravity, full profile');
    exp_save(S, R, f);
else
    fprintf('\n  Build, Start, 60 s, Stop, then   exp_save(S).   Note the plateau offsets (friction).\n');
end
