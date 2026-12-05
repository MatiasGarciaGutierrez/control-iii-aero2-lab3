function R = exp_run(S, label)
%EXP_RUN  Simulate the model prepared by exp_prepare with the gains and references that are
%   in the base workspace now, and return one result struct R (time, references, angles,
%   rotor speeds, voltages, metrics).  Simulation only.
%
%   R = exp_run(S)            label = S.name
%   R = exp_run(S, 'Kd x 0.5')
%
%   logdata columns of the model: psi_ref psi theta_ref theta w_main w_tail V_main V_tail

if nargin < 2, label = S.name; end
assert(strcmp(S.mode, 'sim'), 'exp_run:mode', 'exp_run is for simulation; on the lab PC press Start and use exp_save(S).');

o = sim(S.mdl, 'ReturnWorkspaceOutputs', 'on');
d = o.logdata;
t = o.logtime;

R = struct();
R.label = label;
R.t   = t(:);
R.ref = d(:, [1 3]);          % [psi_ref theta_ref]
R.q   = d(:, [2 4]);          % [psi theta]       (quantised measurements)
R.w   = d(:, [5 6]);          % [w_main w_tail]
R.V   = d(:, [7 8]);          % [V_main V_tail]
R.e   = R.q - R.ref;

Ts = median(diff(R.t));
n  = max(1, round(0.1/Ts));   % 0.1 s window: everything faster than that is "chatter"
R.rms_e    = sqrt(mean(R.e.^2));
R.peak_e   = max(abs(R.e));
R.Vpeak    = max(abs(R.V));
R.Vchatter = sqrt(mean((R.V - movmean(R.V, n)).^2));   % RMS of the fast part of V (noise through Kd)
R.sat      = mean(abs(R.V) >= 23.9);                   % fraction of samples at the 24 V limit
R.wchatter = sqrt(mean((R.w - movmean(R.w, n)).^2));   % rotor-speed ripple (what the Motor Speeds scope shows)

R.gains = [baseVar('Kp') baseVar('Kd') baseVar('Ki')];
R.law   = S.law;
R.rate  = S.rate;
R.wn    = S.wn;
R.zeta  = S.zeta;
R.x0    = S.x0;

fprintf('  %-34s e_rms  %.4f %.4f | e_peak %.4f %.4f | |V|max %4.1f V | V chatter %.2f %.2f V | sat %4.1f %%\n', ...
        label, R.rms_e, R.peak_e, max(R.Vpeak), R.Vchatter, 100*max(R.sat));
end

function v = baseVar(n)
if evalin('base', sprintf('exist(''%s'', ''var'')', n)), v = evalin('base', n); else, v = NaN; end
end
