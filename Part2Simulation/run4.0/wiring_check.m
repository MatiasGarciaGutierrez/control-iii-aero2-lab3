%WIRING_CHECK  Run 4.0 diagnostic: which wiring / gain set reproduces the ~1.1 Hz oscillation
%  seen on the AERO 2 (both axes, present from ~0.3-0.5 s, before the reference moves)?
%
%  Cases (60 s, run-4.0 reference, meas_on = 1, model edited IN MEMORY only, never saved)
%    A   design gains (Kp 2.5626, Kd 2.6373, Ki 0), device wiring: Kd*du/dt of the quantised error
%    B   design gains, Kd*(d(ref)/dt - dangle), dangle = wn^2 s/(s^2+2 zeta wn s+wn^2) * angle_q
%        (QUARC "Second-Order Low-Pass Filter", derivative output; wn 10 rad/s, zeta 0.8)
%    B5 / B20   as B with wn = 5 / 20 rad/s
%    C   run-3.1 gains (2.5 / 2 / 1), device wiring as A
%    D   run-3.1 gains, filter wiring as B
%
%  Analysis per record and axis (yaw, pitch)
%    0.2 Hz gain and phase of angle/ref (least squares, 10-60 s)
%    tracking error e = ref - angle, high-passed at 0.5 Hz (filtfilt), 10-60 s:
%      dominant frequency in 0.5-10 Hz and its amplitude (LS at the FFT peak), amplitude of the
%      largest component in 0.9-1.4 Hz
%    0-2 s (reference still zero): peak-to-peak of the angle, first time |angle| > 0.01 rad
%    simulations: max |V| and % of samples at the +-24 V amplifier limit
%  The hardware step runs get the same high-frequency metrics (is there a ~1.1 Hz component?).
%
%  Outputs (this folder): wiring_check.png, wiring_check.txt.  Nothing else is written.

here = fileparts(mfilename('fullpath'));
p2s  = fileparts(here);                                 % Part2Simulation
root = fileparts(p2s);
addpath(p2s);
hwdir = fullfile(root, 'Part2HardwareRun', 'output_figures');
mdlfile = fullfile(p2s, 'lin_feedback_simplified.slx');
mdl = 'lin_feedback_simplified';

% private cache / codegen folder (another MATLAB may run concurrently)
T = fullfile(tempdir, sprintf('wiring_check_%d', feature('getpid')));
if ~exist(T, 'dir'), mkdir(T); end
oldCfg = Simulink.fileGenControl('getConfig');
Simulink.fileGenControl('set', 'CacheFolder', T, 'CodeGenFolder', T);
cCfg = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', oldCfg));

gDesign = [2.5626 2.6373 0];       % placeholder, replaced by the exact nlc_setup values below
g31     = [2.5 2 1];
cases = struct('id',   {'A',      'B',      'B5',     'B20',    'C',      'D'}, ...
               'gain', {'design', 'design', 'design', 'design', 'run3.1', 'run3.1'}, ...
               'wire', {'dudt',   'lpf2',   'lpf2',   'lpf2',   'dudt',   'lpf2'}, ...
               'wn',   {NaN,      10,       5,        20,       NaN,      10}, ...
               'delay', {0,       0,        0,        0,        0,        0});
% sensitivity: extra pure delay on the outer-loop outputs v (stands in for phase lag the model
% lacks, e.g. slower thrust response on the device); design gains, both wirings
for dly = [0.03 0.06 0.1]
    tag = sprintf('d%02.0f', 1000*dly/10);              % d03, d06, d10 (x10 ms)
    cases(end+1) = struct('id', ['A' tag], 'gain', 'design', 'wire', 'dudt', 'wn', NaN, 'delay', dly); %#ok<SAGROW>
    cases(end+1) = struct('id', ['B' tag], 'gain', 'design', 'wire', 'lpf2', 'wn', 10, 'delay', dly);  %#ok<SAGROW>
end
zeta = 0.8;

%% hardware
[refHW, hw4] = read_hw_fig(fullfile(hwdir, 'run4.0-sinewavetracking.fig'));
hw4.label = 'AERO 2 run 4.0';
R = struct('name', {}, 'm', {});
R(end+1) = struct('name', 'HW 4.0', 'm', analyse(refHW.t, refHW.q, hw4.q, [], true));

%% simulations
SIM = struct('id', {}, 'S', {});
for k = 1:numel(cases)
    c = cases(k);
    W = workspaceVars(p2s, c.gain, g31);
    if k == 1, gDesign = [W.Kp W.Kd W.Ki]; end
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    load_system(mdlfile);
    notes = rewire(mdl, c.wire, c.wn, zeta, c.delay);
    in = Simulink.SimulationInput(mdl);
    fn = fieldnames(W);
    for j = 1:numel(fn), in = in.setVariable(fn{j}, W.(fn{j})); end
    fprintf('--- case %s: Kp %.4f Kd %.4f Ki %g, wiring %s %s\n', c.id, W.Kp, W.Kd, W.Ki, c.wire, ...
            iff(strcmp(c.wire, 'lpf2'), sprintf('(wn %g, zeta %g)', c.wn, zeta), ''));
    fprintf('    %s\n', notes{:});
    out = sim(in);
    close_system(mdl, 0);                               % never saved
    ld = out.logdata; lt = out.logtime;
    if isstruct(ld), ld = ld.signals.values; end
    if isstruct(lt), lt = lt.signals.values; end
    S = struct('t', lt(:), 'ref', ld(:, [1 3]), 'q', ld(:, [2 4]), 'V', ld(:, [7 8]));
    SIM(end+1) = struct('id', c.id, 'S', S); %#ok<SAGROW>
    R(end+1) = struct('name', ['sim ' c.id], 'm', analyse(S.t, S.ref, S.q, S.V, true)); %#ok<SAGROW>
end

%% hardware step runs: high-frequency content only
steps = {'run0.0-NothingChanged.fig', 'HW 0.0'; 'run1.0-dampening.fig', 'HW 1.0'; ...
         'run1.1-heavier-dampening.fig', 'HW 1.1'; 'run2.0-20percentU.fig', 'HW 2.0'; ...
         'run2.1-50percentU.fig', 'HW 2.1'; 'run3.0.fig', 'HW 3.0'; 'run3.1-WithKiOn.fig', 'HW 3.1'};
for k = 1:size(steps, 1)
    [r, h] = read_hw_fig(fullfile(hwdir, steps{k, 1}));
    R(end+1) = struct('name', steps{k, 2}, 'm', analyse(r.t, r.q, h.q, [], false)); %#ok<SAGROW>
end

%% table
caseTxt = containers.Map();
caseTxt('HW 4.0') = 'AERO 2, run 4.0 (0.2 Hz sines)';
for k = 1:numel(cases)
    c = cases(k);
    g = iff(strcmp(c.gain, 'design'), gDesign, g31);
    w = iff(strcmp(c.wire, 'dudt'), 'Kd*du/dt(error), dangle unused', ...
            sprintf('Kd*(dref/dt - dangle), LPF2 wn %g z %g', c.wn, zeta));
    if c.delay > 0, w = sprintf('%s; + %g ms delay on v', w, 1000*c.delay); end
    caseTxt(['sim ' c.id]) = sprintf('Kp %.4g Kd %.4g Ki %g; %s', g, w);
end
for k = 1:size(steps, 1), caseTxt(steps{k, 2}) = [steps{k, 1} ' (step references)']; end

fid = fopen(fullfile(here, 'wiring_check.txt'), 'w');
cF = onCleanup(@() fclose(fid));
pr = @(varargin) fprintf(fid, varargin{:});
pr('WIRING_CHECK  run 4.0 (0.2 Hz sines, yaw 0.5 rad, pitch 0.3 rad, envelope from t = 2 s)\n');
pr('generated %s by Part2Simulation/run4.0/wiring_check.m (model edited in memory only)\n\n', datestr(now, 'yyyy-mm-dd HH:MM'));
pr('Records\n');
for k = 1:numel(R), pr('  %-8s %s\n', R(k).name, caseTxt(R(k).name)); end
pr(['\nColumns (per axis Y = yaw, P = pitch)\n' ...
    '  g, ph    : 0.2 Hz gain |angle/ref| and phase [deg], least squares 10-60 s\n' ...
    '  fdom, A  : dominant frequency [Hz] in 0.5-10 Hz of e = ref - angle (high-pass 0.5 Hz), 10 s - end,\n' ...
    '             and its amplitude [rad] (LS sinusoid at that frequency); for the sine records the\n' ...
    '             harmonics of 0.2 Hz (+-0.03 Hz) are skipped\n' ...
    '  A1.1     : amplitude [rad] of the largest component in 0.9-1.4 Hz (same signal; without an\n' ...
    '             oscillation this is the 1.0 / 1.2 Hz reference harmonic or noise)\n' ...
    '  pp0-2    : peak-to-peak of the angle [rad] in 0-2 s (all references still zero there)\n' ...
    '  ton      : first time [s] with |angle| > 0.01 rad (6.5 / 3.3 encoder counts yaw / pitch), "-" = never in 0-2 s\n' ...
    '  |V|max, sat%%: max |V1|, |V2| [V] and %% of samples at the 24 V limit (V1 main/pitch, V2 tail/yaw)\n\n']);
hdr = sprintf('%-8s | %5s %6s %5s %6s | %5s %6s %6s | %5s %6s %6s | %6s %6s %5s %5s | %5s %5s %5s %5s\n', ...
    'record', 'gY', 'phY', 'gP', 'phP', 'fdomY', 'AY', 'A1.1Y', 'fdomP', 'AP', 'A1.1P', ...
    'pp02Y', 'pp02P', 'tonY', 'tonP', '|V1|', '|V2|', 'sat1', 'sat2');
pr('%s%s\n', hdr, repmat('-', 1, numel(hdr) - 1));
for k = 1:numel(R)
    m = R(k).m;
    pr('%-8s | %s %s %s %s | %5.3f %6.4f %6.4f | %5.3f %6.4f %6.4f | %6.4f %6.4f %5s %5s | %s %s %s %s\n', R(k).name, ...
        num(m.g(1), '%5.3f'), num(m.ph(1), '%6.1f'), num(m.g(2), '%5.3f'), num(m.ph(2), '%6.1f'), ...
        m.fdom(1), m.Adom(1), m.A11(1), m.fdom(2), m.Adom(2), m.A11(2), ...
        m.pp02(1), m.pp02(2), ton(m.ton(1)), ton(m.ton(2)), ...
        num(m.Vmax(1), '%5.1f'), num(m.Vmax(2), '%5.1f'), num(m.sat(1), '%5.1f'), num(m.sat(2), '%5.1f'));
end
pr('\nNotes\n');
pr('  - Simulation: lin_feedback_simplified.slx with meas_on = 1 (encoder quantisation 2*pi/4096 yaw,\n');
pr('    2*pi/2048 pitch, after white noise of std 0.0005 rad on the angles); no friction, no motor dead zone, ideal\n');
pr('    actuators apart from the +-24 V amplifier and the model''s speed loops.\n');
pr('  - "dudt": in Subsystem3 (yaw) and Subsystem2 (pitch) the Derivative block differentiates the\n');
pr('    error Sum2 = ref - angle_q and the minus input of "de" is grounded (as on the device).\n');
pr('  - "lpf2": Derivative differentiates ref (as on disk); dpsi/dtheta come from two Transfer Fcn\n');
pr('    blocks wn^2 s/(s^2 + 2 zeta wn s + wn^2) fed by the quantised angles (plant rate outputs unused).\n');
clear cF

%% figure: scope comparison (0-60 s and 0-8 s zoom) + error spectra, stacked in one PNG
% the four hypothesis cases A-D against the hardware (none reproduces the oscillation; the
% wn and delay sensitivity cases are in the table only)
show = {'A', 'B', 'C', 'D'};
tr = hw4;  tr.color = [];  tr.label = 'AERO 2';
for k = 1:numel(show)
    s = SIM(strcmp({SIM.id}, show{k})).S;
    tr(end+1) = struct('t', s.t, 'q', s.q, 'label', ['sim ' show{k}], 'color', []); %#ok<SAGROW>
end
tr(5).color = [0.9 0.9 0.9];
tmp1 = fullfile(T, 'p1.png'); tmp2 = fullfile(T, 'p2.png'); tmp3 = fullfile(T, 'p3.png');
f1 = scope_plot(refHW, tr, 'Legend', true, 'File', tmp1, 'Title', ...
    ["Run 4.0 (0-60 s): AERO 2 vs simulation cases A-D, meas\_on = 1", ...
     "A/C: Kd du/dt of the error (device wiring);  B/D: Kd (dref/dt - LPF2 dangle, wn 10, \zeta 0.8);  A/B design gains, C/D run-3.1 gains"]);
f2 = scope_plot(refHW, tr, 'Legend', false, 'XLim', [0 8], 'File', tmp2, ...
    'Title', 'zoom 0-8 s: on the device the 1.1 Hz oscillation grows from t = 0.3 s, before the reference moves (t = 2 s); no simulation case does');
f3 = spectraFig(R, {'HW 4.0', 'sim A', 'sim B', 'sim C', 'sim D'}, refHW, hw4, SIM);
exportgraphics(f3, tmp3, 'Resolution', 200, 'BackgroundColor', 'current');
close([f1 f2 f3]);
I = {imread(tmp1), imread(tmp2), imread(tmp3)};
wmax = max(cellfun(@(x) size(x, 2), I));
for k = 1:3
    x = I{k};
    if size(x, 2) < wmax
        pad = repmat(reshape(uint8(255*[0.157 0.157 0.157]), 1, 1, 3), size(x, 1), wmax - size(x, 2));
        x = [x, pad]; %#ok<AGROW>
    end
    I{k} = x;
end
imwrite(cat(1, I{:}), fullfile(here, 'wiring_check.png'));
type(fullfile(here, 'wiring_check.txt'));

% ==========================================================================================
function W = workspaceVars(p2s, gainSet, g31)
% nlc_setup + the run-4.0 block of nlc_full_hardware_run.m, then the gain set
run(fullfile(p2s, 'nlc_setup.m'));
t = U_v.Time;  env = (1 - (1 + (t-2)/2.5).*exp(-(t-2)/2.5)).*(t >= 2);
U_v = timeseries(0.5*sin(2*pi*0.2*(t-2)).*env, t);
U_h = timeseries(0.3*sin(2*pi*0.2*(t-2)).*env, t);
clear t env
if strcmp(gainSet, 'run3.1'), Kp = g31(1); Kd = g31(2); Ki = g31(3); end
meas_on = 1;
W = struct();
v = who;
for k = 1:numel(v)
    x = eval(v{k});
    if isnumeric(x) || islogical(x) || isa(x, 'timeseries'), W.(v{k}) = x; end
end
end

function notes = rewire(mdl, wire, wn, zeta, delay)
notes = {};
if delay > 0                                   % Transport Delay after each outer loop's output v
    for sub = {'Subsystem3', 'Subsystem2'}
        ph = get_param([mdl '/' sub{1}], 'PortHandles');
        lh = get_param(ph.Outport(1), 'Line');
        dst = get_param(lh, 'DstPortHandle');
        delete_line(lh);
        pos = get_param([mdl '/' sub{1}], 'Position');
        blk = [mdl '/extra delay ' sub{1}];
        add_block('simulink/Continuous/Transport Delay', blk, 'DelayTime', num2str(delay), ...
                  'Position', [pos(3)+15 pos(2) pos(3)+45 pos(2)+20]);
        bp = get_param(blk, 'PortHandles');
        add_line(mdl, ph.Outport(1), bp.Inport(1), 'autorouting', 'on');
        for j = 1:numel(dst), add_line(mdl, bp.Outport(1), dst(j), 'autorouting', 'on'); end
        notes{end+1} = sprintf('root: %g ms Transport Delay after %s/v', 1000*delay, sub{1}); %#ok<AGROW>
    end
end
for sub = {[mdl '/Subsystem3'], [mdl '/Subsystem2']}       % yaw, pitch
    s = sub{1};
    switch wire
        case 'dudt'      % Derivative <- Sum2 (ref - angle), de(2) <- Ground, dangle -> Terminator
            cutInput([s '/Derivative'], 1);
            add_line(s, 'Sum2/1', 'Derivative/1', 'autorouting', 'on');
            cutInput([s '/de'], 2);
            pos = get_param([s '/de'], 'Position');
            add_block('simulink/Sources/Ground', [s '/no rate'], 'Position', [pos(1)-70 pos(4)+10 pos(1)-50 pos(4)+30]);
            add_line(s, 'no rate/1', 'de/2', 'autorouting', 'on');
            dp = get_param([s '/dangle'], 'Position');
            add_block('simulink/Sinks/Terminator', [s '/rate unused'], 'Position', [dp(3)+30 dp(2) dp(3)+50 dp(4)]);
            add_line(s, 'dangle/1', 'rate unused/1', 'autorouting', 'on');
            notes{end+1} = sprintf('%s: Kd*du/dt of ref - angle_q, dangle unused', s); %#ok<AGROW>
        case 'lpf2'      % subsystem wiring stays: Derivative <- ref, de = d(ref)/dt - dangle
            assert(strcmp(portSource([s '/Derivative'], 1), 'ref') && strcmp(portSource([s '/de'], 2), 'dangle'), ...
                   'wiring_check:wiring', '%s is not wired as d(ref)/dt - dangle on disk', s);
    end
end
if strcmp(wire, 'lpf2')
    plant = [mdl '/Twin rotor (simplified model)'];
    pp = get_param(plant, 'PortHandles');
    spec = {2, 1, 'dpsi', 'rate filter yaw'; 4, 3, 'dtheta', 'rate filter pitch'};
    num = sprintf('[%.10g 0]', wn^2);
    den = sprintf('[1 %.10g %.10g]', 2*zeta*wn, wn^2);
    for k = 1:2
        gt = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'Goto', 'GotoTag', spec{k, 3});
        gt = gt{1};
        lh = get_param(pp.Outport(spec{k, 1}), 'Line');
        if lh > 0, delete_line(lh); end
        blk = [mdl '/' spec{k, 4}];
        gp = get_param(gt, 'Position');
        add_block('simulink/Continuous/Transfer Fcn', blk, 'Numerator', num, 'Denominator', den, ...
                  'Position', [gp(1)-150 gp(2)-8 gp(1)-40 gp(4)+8]);
        bp = get_param(blk, 'PortHandles');
        add_line(mdl, pp.Outport(spec{k, 2}), bp.Inport(1), 'autorouting', 'on');
        add_line(mdl, bp.Outport(1), get_param(gt, 'PortHandles').Inport(1), 'autorouting', 'on');
        notes{end+1} = sprintf('root: %s = %s/%s of the quantised angle -> Goto %s', spec{k, 4}, num, den, spec{k, 3}); %#ok<AGROW>
    end
end
end

function src = portSource(blk, k)
ph = get_param(blk, 'PortHandles');
lh = get_param(ph.Inport(k), 'Line');
src = '';
if lh > 0
    sb = get_param(lh, 'SrcBlockHandle');
    if sb > 0, src = get_param(sb, 'Name'); end
end
end

function cutInput(blk, k)
ph = get_param(blk, 'PortHandles');
lh = get_param(ph.Inport(k), 'Line');
if lh > 0, delete_line(lh); end
end

function m = analyse(t, ref, q, V, isSine)
t = t(:); dt = median(diff(t)); fs = 1/dt;
m.g = [NaN NaN]; m.ph = [NaN NaN];
[bh, ah] = butter(2, 0.5/(fs/2), 'high');
for a = 1:2
    w = t >= 10 & t <= 60;
    if isSine
        Cy = lsAmp(t(w), q(w, a), 0.2);  Cr = lsAmp(t(w), ref(w, a), 0.2);
        m.g(a) = abs(Cy)/abs(Cr);  m.ph(a) = rad2deg(angle(Cy/Cr));
    end
    e = filtfilt(bh, ah, ref(:, a) - q(:, a));
    e = e(w);  tw = t(w);
    [fr, A] = ampSpec(e, fs);
    s = fr >= 0.5 & fr <= 10;
    if isSine, s = s & abs(fr/0.2 - round(fr/0.2)) > 0.15; end   % skip harmonics of the 0.2 Hz reference (+-0.03 Hz)
    [~, i] = max(A(s));  f0 = fr(s);  f0 = f0(i);
    m.fdom(a) = f0;  m.Adom(a) = abs(lsAmp(tw, e, f0));
    s = fr >= 0.9 & fr <= 1.4;  [~, i] = max(A(s));  f1 = fr(s);  f1 = f1(i);
    m.A11(a) = abs(lsAmp(tw, e, f1));  m.f11(a) = f1;
    m.spec{a} = [fr(fr <= 5), A(fr <= 5)];
    w0 = t <= 2;
    m.pp02(a) = max(q(w0, a)) - min(q(w0, a));
    i0 = find(abs(q(w0, a)) > 0.01, 1);
    if isempty(i0), m.ton(a) = NaN; else, m.ton(a) = t(i0); end
end
if isempty(V)
    m.Vmax = [NaN NaN]; m.sat = [NaN NaN];
else
    m.Vmax = max(abs(V));  m.sat = 100*mean(abs(V) >= 24 - 1e-6);
end
end

function C = lsAmp(t, y, f)
% least squares y ~ c0 + Re(C exp(i 2 pi f t)); returns the complex amplitude C
X = [ones(size(t)), cos(2*pi*f*t), sin(2*pi*f*t)];
b = X \ y(:);
C = b(2) - 1i*b(3);
end

function [fr, A] = ampSpec(e, fs)
% single-sided amplitude spectrum (Hann window, zero padded), scaled to sinusoid amplitude
N = numel(e);  w = hann(N);  nf = 2^nextpow2(8*N);
F = fft((e(:) - mean(e)).*w, nf);
fr = (0:nf/2)'*fs/nf;
A = 2*abs(F(1:nf/2+1))/sum(w);
end

function f = spectraFig(R, names, refHW, hw4, SIM) %#ok<INUSD>
bg = [0.157 0.157 0.157]; gridc = [0.69 0.69 0.69];
cols = [0.075 0.62 1; 1 0.5 0.1; 1 0.3 1; 0.3 0.9 0.3; 0.9 0.9 0.9; 0.6 0.4 1; 0.2 0.8 0.8];
f = figure('Color', bg, 'Position', [80 80 1100 420], 'InvertHardcopy', 'off');
try, f.Theme = 'dark'; catch, end %#ok<CTCH>
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ttl = {'yaw: spectrum of e = ref - \psi (HP 0.5 Hz, 10-60 s)', 'pitch: spectrum of e = ref - \theta (HP 0.5 Hz, 10-60 s)'};
for a = 1:2
    ax = nexttile(tl); hold(ax, 'on');
    set(ax, 'Color', 'k', 'XColor', gridc, 'YColor', gridc, 'GridColor', gridc, 'GridAlpha', 0.4, ...
        'XGrid', 'on', 'YGrid', 'on', 'Box', 'on', 'FontSize', 9, 'YScale', 'log');
    hh = gobjects(0); ll = {};
    for k = 1:numel(names)
        r = R(strcmp({R.name}, names{k}));
        if isempty(r), continue; end
        S = r.m.spec{a};
        lw = 1; if k == 1, lw = 2; end
        hh(end+1) = plot(ax, S(:, 1), max(S(:, 2), 1e-5), 'Color', cols(k, :), 'LineWidth', lw); %#ok<AGROW>
        ll{end+1} = names{k}; %#ok<AGROW>
    end
    xlim(ax, [0.5 5]); ylim(ax, [1e-4 0.3]);
    xlabel(ax, 'frequency [Hz]', 'Color', gridc); ylabel(ax, 'amplitude [rad]', 'Color', gridc);
    title(ax, ttl{a}, 'Color', [1 1 1], 'FontWeight', 'normal', 'FontSize', 9);
    if a == 2
        legend(ax, hh, ll, 'TextColor', [1 1 1], 'Color', [0.1 0.1 0.1], 'EdgeColor', gridc, 'FontSize', 8, 'Location', 'northeast');
    end
end
end

function s = num(x, fmt)
if isnan(x), s = sprintf(regexprep(fmt, '%(\d+).*', '%$1s'), '-'); else, s = sprintf(fmt, x); end
end

function s = ton(x)
if isnan(x), s = '-'; else, s = sprintf('%.2f', x); end
end

function y = iff(c, a, b)
if c, y = a; else, y = b; end
end
