function S = sim_run(varargin)
%SIM_RUN  Simulate lin_feedback_simplified.slx (this folder) with the variables of the CALLER's
%   workspace, i.e. nlc_setup followed by the run block of the run script.
%   The model on disk is not changed: everything is passed through a Simulink.SimulationInput.
%
%   S = sim_run                      % plant starts at rest
%   S = sim_run('x0', x0)            % plant initial state [psi theta dpsi dtheta w_main w_tail]
%   S = sim_run('Restart', hw, 'Disturb', D)
%       piecewise prediction on the time grid of the hardware record hw (read_hw_fig):
%       one simulation from t = 0 to the first band of D (K x 2 [t0 t1]), then a new one from
%       the end of each band to the start of the next band (or to the end of the record).
%       Each starts from the measured state at its start time: angles and rates from a
%       least-squares line through the first 'FitWindow' s of the record; rotor speeds,
%       speed-loop integrators and filters set to the steady values of the control law at
%       that state. Inside the bands the simulated columns are NaN.
%
%   S.t        (N x 1)  logtime
%   S.logdata  (N x 8)  [yaw ref, yaw, pitch ref, pitch, w_main, w_tail, V1, V2]
%   S.ref      struct t, q = [yaw ref, pitch ref]
%   S.sim      struct t, q = [yaw pitch], label 'simulation'
%   S.V        (N x 2)  the two saturated motor voltages (columns 7-8)
%   S.gains    Kp, Kd, Ki, speed-loop gains;  S.x0
%   with 'Restart' also: S.seg (M x 2) [t_start t_end] of each piece, S.x0 (M x 6) the plant
%   state each piece starts from

p = inputParser;
p.addParameter('x0', [], @isnumeric);
p.addParameter('Restart', [], @(h) isempty(h) || isstruct(h));
p.addParameter('Disturb', zeros(0, 2), @isnumeric);
p.addParameter('FitWindow', 0.15, @isnumeric);
p.parse(varargin{:});
x0 = p.Results.x0;

here = fileparts(mfilename('fullpath'));
mdl = 'lin_feedback_simplified';

% cache / code generation in a private temp folder: no slprj or .slxc in the repository
cache = fullfile(tempdir, sprintf('lab3_simB_%d', feature('getpid')));
if ~exist(cache, 'dir'), mkdir(cache); end
oldCfg = Simulink.fileGenControl('getConfig');
Simulink.fileGenControl('set', 'CacheFolder', cache, 'CodeGenFolder', cache);
c1 = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', oldCfg));

if bdIsLoaded(mdl), close_system(mdl, 0); end
load_system(fullfile(here, [mdl '.slx']));
c2 = onCleanup(@() close_system(mdl, 0));      % never saved

in = Simulink.SimulationInput(mdl);
names = evalin('caller', 'who');
W = struct();
for k = 1:numel(names)
    v = evalin('caller', names{k});
    if isnumeric(v) || islogical(v) || isa(v, 'timeseries')
        in = in.setVariable(names{k}, v);
        W.(names{k}) = v;
    end
end
if ~isempty(p.Results.Restart)
    [lt, ld, seg, X0] = restarts(in, W, p.Results.Restart, p.Results.Disturb, p.Results.FitWindow);
else
    if ~isempty(x0)
        in = in.setBlockParameter([mdl '/Twin rotor (simplified model)/x'], ...
                                  'InitialCondition', mat2str(x0(:)'));
    end
    [lt, ld] = logged(sim(in));
end

S = struct();
S.t = lt;
S.logdata = ld;
S.ref = struct('t', lt, 'q', ld(:, [1 3]));
S.sim = struct('t', lt, 'q', ld(:, [2 4]), 'label', 'simulation');
S.V = ld(:, [7 8]);
S.gains = struct('Kp', W.Kp, 'Kd', W.Kd, 'Ki', W.Ki, 'kp_PI_motor', W.kp_PI_motor, ...
                 'ki_PI_motor', W.ki_PI_motor, 'kw_PI_motor', W.kw_PI_motor, 'meas_on', W.meas_on);
S.x0 = x0;
if ~isempty(p.Results.Restart), S.seg = seg; S.x0 = X0; end
end

function [lt, ld] = logged(out)
ld = out.logdata; lt = out.logtime;
if isstruct(ld), ld = ld.signals.values; end
if isstruct(lt), lt = lt.signals.values; end
lt = lt(:);
end

function [t, ld, seg, X0] = restarts(in, W, hw, D, Tfit)
% piecewise simulation on the time grid of the hardware record, NaN inside the bands D
t = hw.t(:);
D = sortrows(D);
seg = [[0; D(:, 2)], [D(:, 1); t(end)]];
seg = seg(seg(:, 2) > seg(:, 1), :);
ld = NaN(numel(t), 8);
ld(:, 1) = interp1(W.U_v.Time, W.U_v.Data(:), t, 'previous', 'extrap');   % references everywhere
ld(:, 3) = interp1(W.U_h.Time, W.U_h.Data(:), t, 'previous', 'extrap');

% layout of all model states (structure format), from a zero-length run
in0 = in.setModelParameter('StopTime', '0', 'SaveFinalState', 'on', 'FinalStateName', 'xF', ...
                           'SaveFormat', 'Structure');
xs = sim(in0).xF;
X0 = zeros(size(seg, 1), 6);
for k = 1:size(seg, 1)
    k0 = find(t >= seg(k, 1) - 1e-9, 1);              % first record sample of the piece
    t0 = t(k0);
    w = t >= t0 - 1e-9 & t <= t0 + Tfit + 1e-9;
    q0 = zeros(1, 2); dq0 = zeros(1, 2);
    for a = 1:2                                       % LS line: value at t0 and slope
        c = polyfit(t(w) - t0, hw.q(w, a), 1);
        q0(a) = c(2); dq0(a) = c(1);
    end
    [xs, X0(k, :)] = steadyStates(xs, W, q0, dq0, [ld(k0, 1) ld(k0, 3)]);
    ink = in.setModelParameter('StopTime', sprintf('%.6f', seg(k, 2) - t0), ...
                               'LoadInitialState', 'on', 'InitialState', 'xInit');
    ink = ink.setVariable('xInit', xs);
    [lt, lk] = logged(sim(ink));
    m = t >= t0 - 1e-9 & t <= seg(k, 2) + 1e-9;
    sk = interp1(lt + t0, lk(:, [2 4:8]), t(m), 'linear', 'extrap');
    ld(m, [2 4:8]) = sk;
end
end

function [xs, x0] = steadyStates(xs, W, q, dq, r)
% plant at angles q, rates dq; rotor speeds = the speeds the control law commands at that state
% (as if the speed loops had settled), speed-loop integrators and filters consistent with them
aw = 5.78;  bw = 96.532;  R = 7.442414812;  Km = 0.042;     % motor constants of the plant block
v  = W.Kp*(r(:) - q(:)) - W.Kd*dq(:);                       % outer loop, d(ref)/dt = 0, int(e) = 0
th = q(2);
den  = W.L^2*W.kF^2 + W.kT^2;
tauc = (1/den)*[-W.kT, W.L*W.kF; W.L*W.kF, W.kT]*[1/cos(th) 0; 0 1]*(v + [0; W.G*sin(th)]);
wr = sign(tauc).*sqrt(abs(tauc));                           % [main; tail] speed references
wmax = bw*24/aw;
wr = min(max(wr, -wmax), wmax);                             % reachable at +-24 V
V  = aw/bw*wr;                                              % voltage that holds that speed
I  = (V + W.kp_PI_motor*wr)/W.ki_PI_motor;                  % I-P loop: u = ki*I - kp*y
x0 = [q(:)' dq(:)' wr(:)'];
for k = 1:numel(xs.signals)
    b = xs.signals(k).blockName;
    if     endsWith(b, '/x'),                 val = x0(:);
    elseif endsWith(b, 'IP_m/Integrator'),    val = I(1);
    elseif endsWith(b, 'IP_t/Integrator'),    val = I(2);
    elseif endsWith(b, 'Transfer Fcn3'),      val = wr(1)/180;  % 180/(s+180): output = 180*state
    elseif endsWith(b, 'Transfer Fcn1'),      val = wr(2)/180;
    elseif endsWith(b, 'ADC delay i'),        val = (V - Km*wr)/R;
    else,                                     val = zeros(size(xs.signals(k).values));
    end
    xs.signals(k).values = reshape(val, size(xs.signals(k).values));
end
xs.time = 0;
end
