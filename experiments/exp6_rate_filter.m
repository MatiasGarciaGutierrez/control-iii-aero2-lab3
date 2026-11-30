%% EXP6  Encoder noise in the Kd term, and the rate filter that removes it  (simulation study)
%
%  WHY.  On the lab PC the outer loops take the rate for the Kd term as du/dt of the quantised
%  error (Inport "dangle" is not connected, this is the professor's wiring and also what we had in
%  Lab 2).  One encoder count is 2*pi/2048 = 0.0031 rad (pitch) or 2*pi/4096 = 0.0015 rad (yaw);
%  one count in one sample Ts = 2 ms is a rate jump of 1.5 rad/s, times Kd = 2.64 is a torque
%  jump of 4 N*m: that is the chatter you see on the voltages and hear on the rotors.
%  The simulation model does not show it because its plant block outputs a (quantised) rate
%  sensor signal and the outer loops use  d(ref)/dt - rate.
%
%  WHAT THIS SCRIPT DOES.  Full reference profile, PD + gravity, four rate sources:
%    asis        simulation as it is (rate sensor)                     = the page's figures
%    dudt        outer loops rewired like the lab PC (du/dt of the error) = what the hardware does now
%    lpf2 wn=10  d(ref)/dt - rate, rate = 2nd-order LPF derivative of the encoder angle,
%                wn = 10 rad/s zeta = 0.8 = the QUARC "Second-Order Low-Pass Filter" block that
%                already exists in the lab model ("System" > "Generate Current State; X")
%    lpf2 wn=20  same, filter twice as fast (less phase lag in the damping, a bit more noise)
%    lpf2 wn=40  same, faster still
%  Metrics: tracking RMS/peak, |V| max, and "V chatter" = RMS of the voltage minus its 0.1 s
%  moving average (the part of the voltage that is only noise).
%
%  ON THE LAB PC the fix is a rewiring in Subsystem2 and Subsystem3 (no new blocks, no new scopes):
%    old:  Sum2 (ref - angle) -> Derivative -> "de" (+);  "de" (-) empty;  dangle unused
%    new:  ref -> Derivative -> "de" (+);  dangle -> "de" (-)
%  and, if wanted, the natural frequency of the QUARC filter block.  exp_prepare(...,'mode','hw',
%  'rate','lpf2','wn',WN) does exactly that in memory; Ctrl+S, then Build.
%
%  Theory check: phase lag of the filter at the closed-loop wn = 1.943 rad/s is
%  atan2(2 zeta wn_f w, wn_f^2 - w^2): 18 deg (wn_f = 10), 9 deg (20), 4.5 deg (40).
%  The damping term loses cos(lag) of its strength: 5 %, 1 %, 0.3 %.

VARIANTS = {'asis', NaN,  'as is: rate sensor (page figures)'; ...
            'dudt', NaN,  'lab wiring: du/dt of the error';     ...
            'lpf2', 10,   'LPF2 wn = 10 (QUARC default)';       ...
            'lpf2', 20,   'LPF2 wn = 20';                       ...
            'lpf2', 40,   'LPF2 wn = 40'};
ZOOM = [20 24];       % seconds, a plateau: any voltage movement there is noise

here = fileparts(mfilename('fullpath')); cd(fileparts(here)); addpath(fullfile(here, 'lib'));
nlc_setup
wn_cl = 5.83/3;                      % closed-loop natural frequency, zeta = 1, ts = 3 s
Kp = 0.5*(Jph+Jth)*wn_cl^2;          % 2.5626 N*m/rad
Kd = 2*0.5*(Jph+Jth)*wn_cl;          % 2.6373 N*m*s/rad
Ki = 0;

runs = [];
fprintf('\nEXP6: encoder noise in the Kd term, full profile, meas_on = %d\n', meas_on);
for k = 1:size(VARIANTS, 1)
    if isnan(VARIANTS{k, 2})
        S = exp_prepare('exp6_rate_filter', 'rate', VARIANTS{k, 1});
    else
        S = exp_prepare('exp6_rate_filter', 'rate', VARIANTS{k, 1}, 'wn', VARIANTS{k, 2});
    end
    runs = [runs, exp_run(S, VARIANTS{k, 3})]; %#ok<AGROW>
end

% phase lag of each filter at the closed-loop natural frequency
fprintf('\n  filter phase lag at w = %.3f rad/s:', wn_cl);
for wf = [10 20 40]
    lag = atan2(2*0.8*wf*wn_cl, wf^2 - wn_cl^2);
    fprintf('  wn_f = %2d: %4.1f deg (damping x %.3f)', wf, lag*180/pi, cos(lag));
end
fprintf('\n');

f1 = exp_plot(runs, 'exp6: rate source for the Kd term, full profile', 'zoom', ZOOM);
f2 = exp_plot(runs([2 3]), 'exp6: lab wiring (du/dt of the error) vs LPF2 wn = 10 (QUARC default)', 'errors', true, 'zoom', ZOOM);
exp_save(S, runs, [f1 f2]);

fprintf(['\n  Read the "V chatter" column: it should drop by an order of magnitude from the lab\n' ...
         '  wiring to the LPF2 variants while e_rms stays the same.  Pick the wn you want and put it\n' ...
         '  in RATE/WN at the top of exp1..exp4 (default there: lpf2, 10 rad/s = the QUARC block as it is).\n']);
