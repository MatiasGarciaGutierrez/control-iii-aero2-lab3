%DRIFT_ANALYSIS  Runs 1.0 / 1.1 (Kp = Ki = 0, references zero): between the hand pushes the
%  pitch drifts at an almost constant speed.  With Kp = 0 the pitch loop is  J*dd(theta) =
%  -Kd*d(theta) + tau_res, so a constant drift speed v means a constant residual torque
%  tau_res = Kd*v  (gravity-compensation error, rotor thrust offset, cable drag, friction).
%  If runs 1.0 (Kd/2) and 1.1 (Kd) give the same tau_res at similar pitch angles, the
%  explanation holds.  Segments = quiet stretches between pushes (CANDIDATES, by eye).
here = fileparts(mfilename('fullpath'));  addpath(fileparts(here));
figdir = fullfile(here, '..', '..', 'Part2HardwareRun', 'output_figures');
Kd0 = 2*0.5*(0.6407 + 0.7164)*5.83/3;          % design Kd = 2.6373
G = 0.0254;                                    % gravity torque amplitude of the model [N m]

runs = {'1.0', 'run1.0-dampening.fig',         0.5*Kd0, [0.5 10.0; 14 20; 25 37.2; 52 57.5]; ...
        '1.1', 'run1.1-heavier-dampening.fig', Kd0,     [1 7.8; 12 16.2; 18.5 21.6; 30 43.8; 51 57]};
rows = {};
for r = 1:size(runs, 1)
    [~, hw] = read_hw_fig(fullfile(figdir, runs{r, 2}));
    seg = runs{r, 4};
    for k = 1:size(seg, 1)
        m = hw.t >= seg(k, 1) & hw.t <= seg(k, 2);
        pth = polyfit(hw.t(m), hw.q(m, 2), 1);    % pitch: slope = drift speed
        pps = polyfit(hw.t(m), hw.q(m, 1), 1);    % yaw
        th = mean(hw.q(m, 2));
        rows(end+1, :) = {runs{r, 1}, runs{r, 3}, seg(k, 1), seg(k, 2), th, pth(1), ...
                          runs{r, 3}*pth(1), G*sin(th), pps(1), runs{r, 3}*pps(1)}; %#ok<SAGROW>
    end
end
T = cell2table(rows, 'VariableNames', {'run', 'Kd', 't0', 't1', 'theta_mean_rad', ...
    'v_pitch_rad_s', 'tau_res_pitch_Nm', 'G_sin_theta_Nm', 'v_yaw_rad_s', 'tau_res_yaw_Nm'});
disp(T);
writetable(T, fullfile(here, 'drift_analysis.csv'));
