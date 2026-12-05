%% EXP5  Ex. 4(c): feedback linearisation (Part I, as on disk) vs PD + gravity (Part II)
%
%  Same model file, same reference profile, meas_on = 1.  Run 1 uses the files exactly as they
%  are on disk (block line tau = Gamma_inv*(M*v+C+D+Grav), gains p_out = 1.2 of nlc_setup).
%  Run 2 applies the two Part II edits in memory (block line tau = Gamma_inv*(v+Grav), gains
%  Kp = 2.5626, Kd = 2.6373, Ki = 0).  This is the comparison shown to the professor.
%  SEE:     equal tracking (RMS within 10-20 %), similar voltages, with a controller that needs
%           only g(q) and Gamma(theta) instead of M, C, g and Gamma.
%  RATE:    'asis' for both (the FBL law needs the rates for C(q,qdot) as well).  Simulation only.

here = fileparts(mfilename('fullpath')); cd(fileparts(here)); addpath(fullfile(here, 'lib'));

% run 1: feedback linearisation, files as on disk
nlc_setup
S = exp_prepare('exp5_fbl_vs_pd', 'law', 'fbl', 'rate', 'asis');
fbl = exp_run(S, sprintf('FBL (old): p_out %.1f, Ki %.3f', p_out, Ki));

% run 2: PD + gravity compensation
wn_cl = 5.83/3;
Kp = 0.5*(Jph+Jth)*wn_cl^2;      % 2.5626 N*m/rad
Kd = 2*0.5*(Jph+Jth)*wn_cl;      % 2.6373 N*m*s/rad
Ki = 0;
S = exp_prepare('exp5_fbl_vs_pd', 'law', 'pd', 'rate', 'asis');
pd = exp_run(S, 'PD + gravity (new)');

runs = [fbl pd];
fprintf('\n  %-22s %8s %9s %9s %10s %8s\n', '', 'yaw RMS', 'pitch RMS', 'yaw peak', 'pitch peak', '|V| peak');
for r = runs
    fprintf('  %-22s %8.4f %9.4f %9.4f %10.4f %6.1f V\n', r.label(1:min(end, 22)), r.rms_e, r.peak_e, max(r.Vpeak));
end
f = exp_plot(runs, 'exp5: feedback linearisation vs PD + gravity, full profile', 'errors', true);
exp_save(S, runs, f);
