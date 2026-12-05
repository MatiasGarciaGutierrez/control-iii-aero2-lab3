%% EXP4  Optional exercise: more damping (Kd x 2 and Kd x 4) on the 20 % profile
%
%  CHANGE:  Kd = 2 x and 4 x 2.6373 N*m*s/rad, Kp unchanged, Ki = 0, profile at 20 %.
%  DO:      same as exp2 run A, only with the professor's agreement, and start with x 2.
%  SEE:     Kd multiplies the rate signal, and that signal comes from a filtered encoder angle
%           (QUARC filter at 10 rad/s, see exp6).  Kd x 2: more rotor ripple, still fine.
%           Kd x 4: IN SIMULATION THE LOOP TURNS INTO A RELAY OSCILLATOR: both voltages become a
%           +/-24 V square wave at about 0.8 Hz, yaw wobbles +/-0.05 rad around the reference
%           (89 % of the samples at the limit).  The filter lag plus the motor lag at high
%           rate gain is the 5(a) story made visible.  Expect the same on the rig: if the
%           rotors go to a steady buzz-buzz-buzz, Stop at once and go back to Kd x 1.
%  STOP IF: as exp2, and especially a rotor speed banging between 0 and 400 rad/s.
%  SIM:     three runs, Kd x 1, x 2, x 4, all at 20 %.

MODE = 'sim';               % 'sim' here, 'hw' on the lab PC
RATE = 'lpf2';  WN = 10;    % rate signal of the Kd term: 'asis' | 'lpf2' (see exp6)
KD_FACTORS = [1 2 4];
SCALE = 0.2;

here = fileparts(mfilename('fullpath')); cd(fileparts(here)); addpath(fullfile(here, 'lib'));
nlc_setup
wn_cl = 5.83/3;
Kp  = 0.5*(Jph+Jth)*wn_cl^2;     % 2.5626 N*m/rad
Kd0 = 2*0.5*(Jph+Jth)*wn_cl;     % 2.6373 N*m*s/rad
Ki  = 0;
U_v.Data = SCALE*U_v.Data;  U_h.Data = SCALE*U_h.Data;
Kd = KD_FACTORS(end)*Kd0;

S = exp_prepare('exp4_kd_x4', 'mode', MODE, 'rate', RATE, 'wn', WN);

if strcmp(MODE, 'sim')
    runs = [];
    for k = 1:numel(KD_FACTORS)
        Kd = KD_FACTORS(k)*Kd0;
        runs = [runs, exp_run(S, sprintf('Kd x %d = %.2f', KD_FACTORS(k), Kd))]; %#ok<AGROW>
    end
    f = exp_plot(runs, 'exp4: Kd x 1, x 2, x 4, profile at 20 %', 'zoom', [20 24]);
    exp_save(S, runs, f);
else
    fprintf(['\n  Kd = %.4f (x4) is in the workspace, profile x %.1f.  Safer: start with   Kd = %.4f   (x2).\n' ...
             '  Build, Start, 60 s, Stop, exp_save(S).  Stop at once if the rotors bang between 0 and full speed.\n'], Kd, SCALE, 2*Kd0);
end
