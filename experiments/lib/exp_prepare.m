function S = exp_prepare(name, varargin)
%EXP_PREPARE  Load lin_feedback_simplified.slx for one experiment and apply the Part II
%   edits IN MEMORY.  Nothing on disk changes unless you press Ctrl+S in the model.
%
%   S = exp_prepare('exp3_full_profile')                 % simulation (default)
%   S = exp_prepare('exp3_full_profile', 'mode', 'hw')   % lab PC: prepare, then Build / Connect / Start by hand
%
%   Name/value options
%     'mode'   'sim' (default) | 'hw'
%     'law'    'pd'  (default): block last line  tau = Gamma_inv*(v+Grav)          (Part II, Ex. 4)
%              'fbl'          : block last line  tau = Gamma_inv*(M*v+C+D+Grav)    (Part I, as on disk)
%     'rate'   where the Kd term takes the angular rate from, see below (default 'asis')
%     'wn'     natural frequency of the 2nd-order rate filter [rad/s], default 10 (QUARC block default)
%     'zeta'   damping of that filter, default 0.8 (QUARC block default)
%     'x0'     plant initial state [psi theta dpsi dtheta w_main w_tail] (sim only, a "push")
%     'model'  model name, default 'lin_feedback_simplified'
%
%   'rate' (the Kd term is  Kd*( d(ref)/dt - rate )  in Subsystem3 = yaw and Subsystem2 = pitch)
%     'asis'  leave the wiring as it is.
%             Simulation model: rate = quantised rate sensor of the plant block.
%             Lab model (professor's wiring): du/dt of the quantised ERROR, Inport dangle unused.
%     'dudt'  simulation only: rewire the outer loops like the lab model (du/dt of the error) so
%             the encoder-quantisation noise shows up in simulation.
%     'lpf2'  rate = derivative output of a 2nd-order low-pass filter of the encoder angle,
%             H(s) = wn^2 s / (s^2 + 2 zeta wn s + wn^2).
%             Simulation: two Transfer Fcn blocks are inserted at the root (angle -> dpsi/dtheta).
%             Lab model: the outer loops are rewired to  d(ref)/dt - dangle  (dangle = second output
%             of the QUARC "Second-Order Low-Pass Filter" block that already exists in "System",
%             which gets wn and zeta).  No new scopes, no new files.
%
%   S is passed to exp_run / exp_plot / exp_save.

p = inputParser;
p.addParameter('mode', 'sim', @(s) any(strcmp(s, {'sim', 'hw'})));
p.addParameter('law', 'pd', @(s) any(strcmp(s, {'pd', 'fbl'})));
p.addParameter('rate', 'asis', @(s) any(strcmp(s, {'asis', 'dudt', 'lpf2'})));
p.addParameter('wn', 10, @isnumeric);
p.addParameter('zeta', 0.8, @isnumeric);
p.addParameter('x0', [], @isnumeric);
p.addParameter('model', 'lin_feedback_simplified', @ischar);
p.parse(varargin{:});
o = p.Results;

libdir = fileparts(mfilename('fullpath'));
S = struct();
S.root   = fileparts(fileparts(libdir));
S.name   = name;
S.mode   = o.mode;
S.law    = o.law;
S.rate   = o.rate;
S.wn     = o.wn;
S.zeta   = o.zeta;
S.x0     = o.x0;
S.mdl    = o.model;
S.outdir = fullfile(S.root, 'experiments', 'results', name);
S.notes  = {};
S.oldLine = 'tau=Gamma_inv*(M*v+C+D+Grav);';
S.newLine = 'tau=Gamma_inv*(v+Grav);   % PD + gravity (Ex. 4): M*v and C removed';
isSim = strcmp(S.mode, 'sim');

if strcmp(S.rate, 'dudt') && ~isSim
    error('exp_prepare:rate', '''dudt'' is a simulation-only option (it reproduces the lab wiring).');
end

%% 1  load the model.  Simulation: always fresh from disk, an earlier experiment may have
%     modified it in memory.  Lab PC: never throw away unsaved manual edits.
if bdIsLoaded(S.mdl)
    if isSim || strcmp(get_param(S.mdl, 'Dirty'), 'off')
        close_system(S.mdl, 0);
    else
        warning('exp_prepare:dirty', '%s is open with unsaved changes; working on that version.', S.mdl);
    end
end
if ~bdIsLoaded(S.mdl)
    f = fullfile(S.root, [S.mdl '.slx']);
    if exist(f, 'file'), load_system(f); else, load_system(S.mdl); end
end

%% 2  the MATLAB Function block, last line (Ex. 4(c))
ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [S.mdl '/MATLAB Function']);
assert(~isempty(ch), 'exp_prepare:chart', 'block "%s/MATLAB Function" not found', S.mdl);
ch = ch(1);
hasOld = contains(ch.Script, S.oldLine);
hasNew = contains(ch.Script, 'tau=Gamma_inv*(v+Grav);');
switch S.law
    case 'pd'
        if hasOld
            ch.Script = strrep(ch.Script, S.oldLine, S.newLine);
            S.notes{end+1} = sprintf('MATLAB Function, last line:  %s   -->   %s', S.oldLine, S.newLine);
        elseif ~hasNew
            error('exp_prepare:block', 'the block has neither the FBL line nor the PD line; look at it by hand.');
        end
    case 'fbl'
        if ~hasOld
            if ~hasNew
                error('exp_prepare:block', 'the block has neither the FBL line nor the PD line; look at it by hand.');
            end
            ch.Script = regexprep(ch.Script, 'tau=Gamma_inv\*\(v\+Grav\);[^\n]*', S.oldLine);
            S.notes{end+1} = sprintf('MATLAB Function, last line restored to Part I:  %s', S.oldLine);
        end
end

%% 3  where the Kd term takes the rate from
subs = outerLoops(S.mdl);
switch S.rate
    case 'asis'
        % nothing
    case 'dudt'
        for k = 1:numel(subs)
            S.notes = [S.notes, wireOuterLoop(subs{k}, 'error')];
        end
    case 'lpf2'
        for k = 1:numel(subs)
            S.notes = [S.notes, wireOuterLoop(subs{k}, 'ref')];
        end
        if isSim
            S.notes = [S.notes, insertRateFilters(S)];
        else
            fb = find_system(S.mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', ...
                             'SourceType', 'Second-Order Low-Pass Filter');
            if isempty(fb)
                S.notes{end+1} = sprintf(['QUARC "Second-Order Low-Pass Filter" block not found: set its natural ' ...
                                          'frequency to %g rad/s and damping to %g by hand (it feeds dpsi/dtheta).'], S.wn, S.zeta);
            else
                for k = 1:numel(fb)
                    set_param(fb{k}, 'input_width', num2str(S.wn), 'input_zeta', num2str(S.zeta));
                    S.notes{end+1} = sprintf('%s: natural frequency %g rad/s, damping %g', fb{k}, S.wn, S.zeta);
                end
            end
        end
end

%% 4  initial state (a push), simulation only
if ~isempty(S.x0)
    if isSim
        icBlock = [S.mdl '/Twin rotor (simplified model)/x'];
        set_param(icBlock, 'InitialCondition', mat2str(S.x0(:)'));
        S.notes{end+1} = sprintf('plant initial state [psi theta dpsi dtheta w_main w_tail] = %s', mat2str(S.x0(:)'));
    else
        S.notes{end+1} = 'x0 ignored on the lab PC: push the arm by hand.';
    end
end

%% 5  gains as the model will read them (base workspace)
S.gains = struct('Kp', baseVar('Kp'), 'Kd', baseVar('Kd'), 'Ki', baseVar('Ki'));
if ~exist(S.outdir, 'dir'), mkdir(S.outdir); end

%% 6  report
fprintf('\n--- %s  (%s, law %s, rate %s', S.name, S.mode, S.law, S.rate);
if strcmp(S.rate, 'lpf2'), fprintf(' wn = %g rad/s zeta = %g', S.wn, S.zeta); end
fprintf(')\n    Kp = %.4f  Kd = %.4f  Ki = %g\n', S.gains.Kp, S.gains.Kd, S.gains.Ki);
if isempty(S.notes)
    fprintf('    model used as on disk.\n');
else
    fprintf('    changed in memory (NOT saved):\n');
    for k = 1:numel(S.notes), fprintf('      - %s\n', S.notes{k}); end
end
if ~isSim
    fprintf(['\n    LAB PC CHECKLIST\n' ...
             '      1. Ctrl+S in the model if the list above is not empty (QUARC builds the saved file).\n' ...
             '      2. Build (Ctrl+B), Connect, Start.  Watch "Position (rad)" and "Motor Speeds (rads/s)".\n' ...
             '      3. After the run type   exp_save(S)   to save logdata/logtime or the scope logs.\n' ...
             '      4. New gains without rebuilding: change Kp/Kd/Ki in the workspace, then Ctrl+D (Update).\n']);
end
end

% ------------------------------------------------------------------------------------------
function v = baseVar(n)
if evalin('base', sprintf('exist(''%s'', ''var'')', n)), v = evalin('base', n); else, v = NaN; end
end

function subs = outerLoops(mdl)
% the two outer-loop subsystems are the ones holding a Gain block with gain "Kd"
g = find_system(mdl, 'SearchDepth', 2, 'BlockType', 'Gain', 'Gain', 'Kd');
subs = unique(get_param(g, 'Parent'));
assert(numel(subs) == 2, 'exp_prepare:outer', 'expected 2 outer-loop subsystems with a Gain "Kd", found %d', numel(subs));
end

function src = portSource(blk, k)
% name of the block feeding input port k of blk ('' when unconnected)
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

function notes = wireOuterLoop(sub, which)
% 'ref'  : Derivative <- ref,  de(2) <- dangle    (simulation wiring: d(ref)/dt - rate)
% 'error': Derivative <- Sum2, de(2) <- Ground    (lab-PC wiring: du/dt of the quantised error)
notes = {};
der = [sub '/Derivative'];
de  = [sub '/de'];
[~, subName] = fileparts(sub);
switch which
    case 'ref'
        if ~strcmp(portSource(der, 1), 'ref')
            cutInput(der, 1);
            add_line(sub, 'ref/1', 'Derivative/1', 'autorouting', 'on');
            notes{end+1} = sprintf('%s: Derivative now differentiates ref (was: the error)', subName);
        end
        if ~strcmp(portSource(de, 2), 'dangle')
            cutInput(de, 2);
            gr = [sub '/no rate'];
            if getSimulinkBlockHandle(gr) > 0, delete_block(gr); end
            tm = [sub '/rate unused'];
            if getSimulinkBlockHandle(tm) > 0, delete_block(tm); end
            add_line(sub, 'dangle/1', 'de/2', 'autorouting', 'on');
            notes{end+1} = sprintf('%s: dangle connected to the minus input of Sum "de"  (Kd term = d(ref)/dt - rate)', subName);
        end
    case 'error'
        if ~strcmp(portSource(der, 1), 'Sum2')
            cutInput(der, 1);
            add_line(sub, 'Sum2/1', 'Derivative/1', 'autorouting', 'on');
            notes{end+1} = sprintf('%s: Derivative now differentiates the error ref - angle (lab wiring)', subName);
        end
        if strcmp(portSource(de, 2), 'dangle')
            cutInput(de, 2);
            pos = get_param(de, 'Position');
            add_block('simulink/Sources/Ground', [sub '/no rate'], 'Position', [pos(1)-70 pos(4)+10 pos(1)-50 pos(4)+30]);
            add_line(sub, 'no rate/1', 'de/2', 'autorouting', 'on');
            dp = get_param([sub '/dangle'], 'Position');
            add_block('simulink/Sinks/Terminator', [sub '/rate unused'], 'Position', [dp(3)+30 dp(2) dp(3)+50 dp(4)]);
            add_line(sub, 'dangle/1', 'rate unused/1', 'autorouting', 'on');
            notes{end+1} = sprintf('%s: dangle disconnected (lab wiring), Kd term = du/dt of the error', subName);
        end
end
end

function notes = insertRateFilters(S)
% simulation: replace the plant's quantised rate outputs by a filtered derivative of the
% quantised ANGLE outputs, H(s) = wn^2 s/(s^2 + 2 zeta wn s + wn^2)  (= QUARC 2nd-order LPF, output 2)
notes = {};
plant = [S.mdl '/Twin rotor (simplified model)'];
assert(getSimulinkBlockHandle(plant) > 0, 'exp_prepare:plant', 'plant block not found (is this the simulation model?)');
pp = get_param(plant, 'PortHandles');
spec = {2, 1, 'dpsi',   'rate filter yaw'; ...      % rate port, angle port, Goto tag, block name
        4, 3, 'dtheta', 'rate filter pitch'};
num = sprintf('[%.10g 0]', S.wn^2);
den = sprintf('[1 %.10g %.10g]', 2*S.zeta*S.wn, S.wn^2);
for k = 1:size(spec, 1)
    gt = find_system(S.mdl, 'SearchDepth', 1, 'BlockType', 'Goto', 'GotoTag', spec{k, 3});
    assert(numel(gt) == 1, 'exp_prepare:goto', 'Goto "%s" not found at the root', spec{k, 3});
    gt = gt{1};
    lh = get_param(pp.Outport(spec{k, 1}), 'Line');
    if lh > 0, delete_line(lh); end
    blk = [S.mdl '/' spec{k, 4}];
    if getSimulinkBlockHandle(blk) > 0, delete_block(blk); end
    gp = get_param(gt, 'Position');
    add_block('simulink/Continuous/Transfer Fcn', blk, 'Numerator', num, 'Denominator', den, ...
              'Position', [gp(1)-150 gp(2)-8 gp(1)-40 gp(4)+8]);
    bp = get_param(blk, 'PortHandles');
    add_line(S.mdl, pp.Outport(spec{k, 2}), bp.Inport(1), 'autorouting', 'on');
    add_line(S.mdl, bp.Outport(1), get_param(gt, 'PortHandles').Inport(1), 'autorouting', 'on');
    notes{end+1} = sprintf('root: "%s" = %s / %s from the quantised angle feeds Goto %s (rate sensor output unused)', ...
                           spec{k, 4}, num, den, spec{k, 3}); %#ok<AGROW>
end
end
