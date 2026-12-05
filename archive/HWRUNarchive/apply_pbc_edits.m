function dst = apply_pbc_edits(srcFile, dstFile)
%APPLY_PBC_EDITS  Turn the feedback-linearising model into the PBC model.
%   dst = APPLY_PBC_EDITS(srcFile, dstFile) copies srcFile to dstFile and
%   1. replaces the last line of the "MATLAB Function" block so that it
%      computes  tau = Gamma_inv*(v+Grav)   (Exercise 4(c): M*v and C go);
%   2. adds a 9-wide "Log signals" Mux  [t psi_ref psi theta_ref theta
%      w_main w_tail V1 V2]  wired to a QUARC "To Host File" block
%      (file pbc_log_h.mat, variable pbc_log). Without QUARC on the machine
%      a plain "To Workspace" block (variable pbc_log) is used instead, so
%      the same function also prepares the simulation copy;
%   3. saves dstFile and, on a release newer than R2021a, also an R2021a
%      export  <dstFile>_R2021a.slx  for the laboratory machines.
%   Nothing else is touched: outer loops, I-P speed loops, saturations,
%   System (HIL) block and scopes stay as they are. The outer-loop gains are
%   the workspace variables Kp, Kd, Ki, so they come from nlc_setup_pbc_hw.m.
%
%   Works on the real-device model (lin_feedback_Lars_Matias.slx) and on the
%   course simulation model (lin_feedback_simplified.slx). Tested in R2025b
%   on both; the real-device result still has to be built on the lab PC.
%
%   Example (lab PC, repository root as Current Folder):
%     nlc_setup_pbc_hw
%     apply_pbc_edits('lin_feedback_Lars_Matias.slx','pbc_hardware.slx')

[~, src] = fileparts(srcFile);
[dstDir, dst] = fileparts(dstFile);
if isempty(dstDir), dstDir = pwd; end
dstFile = fullfile(dstDir, [dst '.slx']);
if strcmp(src, dst), error('Choose a destination name different from the source.'); end

% workspace variables the models need to load (any value will do here)
need = {'Ts','tmax','Kp','Kd','Ki','kp_PI_motor','ki_PI_motor','kw_PI_motor','U_v','U_h','meas_on'};
missing = need(~cellfun(@(n) evalin('base', sprintf('exist(''%s'',''var'')', n)), need));
if ~isempty(missing)
    error('Run nlc_setup_pbc_hw first (missing: %s).', strjoin(missing, ', '));
end

close_system(src, 0); close_system(dst, 0);
load_system(srcFile);
save_system(src, dstFile);          % copy under the new name
close_system(src, 0);
load_system(dstFile);

%% 1. the one-line change in the MATLAB Function block
chart = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [dst '/MATLAB Function']);
if isempty(chart), error('Block "%s/MATLAB Function" not found.', dst); end
oldLine = 'tau=Gamma_inv*(M*v+C+D+Grav);';
newLine = 'tau=Gamma_inv*(v+Grav);   % PBC (Ex. 4): M*v and C removed, g(q) kept';
script = chart.Script;
if ~contains(script, oldLine)
    error(['The block code does not contain the expected line\n   %s\n' ...
           'Edit it by hand (see pbc_matlab_function.m).'], oldLine);
end
chart.Script = strrep(script, oldLine, newLine);
fprintf('[1] MATLAB Function: "%s"  ->  "%s"\n', oldLine, strtok(newLine, '%'));

%% 2. logging: Clock + From tags + references + voltages -> Mux -> file
x0 = 60; y0 = 820;                       % free area below the diagram
addb = @(lib, name, pos, varargin) add_block(lib, [dst '/' name], ...
        'Position', pos, 'MakeNameUnique', 'on', varargin{:});
addb('simulink/Sources/Clock', 'Clock log', [x0 y0 x0+30 y0+30]);
tags = {'psi','theta','w_main','w_tail'};
for k = 1:numel(tags)
    addb('simulink/Signal Routing/From', ['From log ' tags{k}], ...
         [x0 y0+50*k x0+90 y0+50*k+24], 'GotoTag', tags{k});
end
addb('simulink/Signal Routing/Mux', 'Log signals', [x0+200 y0 x0+205 y0+260], 'Inputs', '9');
refYaw   = findBlock(dst, 'FromWorkspace', 'VariableName', 'U_v');
refPitch = findBlock(dst, 'FromWorkspace', 'VariableName', 'U_h');
% +/- 24V1 feeds System port 1 (V1 = main), +/- 24V feeds port 2 (V2 = tail)
satMain = [dst '/+//- 24V1'];  satTail = [dst '/+//- 24V'];   % '/' in a name is written '//'
srcs = {[dst '/Clock log'], refYaw, [dst '/From log psi'], refPitch, [dst '/From log theta'], ...
        [dst '/From log w_main'], [dst '/From log w_tail'], satMain, satTail};
for k = 1:9
    add_line(dst, [stripModel(srcs{k}, dst) '/1'], ['Log signals/' num2str(k)], 'autorouting', 'on');
end
haveQuarc = ~isempty(which('quarc_library')) || exist('quarc_library', 'file') == 4;
if haveQuarc
    try
        load_system('quarc_library');
        addb('quarc_library/Sinks/To Host File', 'To Host File log', [x0+260 y0+110 x0+400 y0+150]);
        add_line(dst, 'Log signals/1', 'To Host File log/1', 'autorouting', 'on');
        setIfPresent([dst '/To Host File log'], {'filename','file_name','FileName'}, 'pbc_log_h.mat');
        setIfPresent([dst '/To Host File log'], {'variable_name','var_name','VariableName'}, 'pbc_log');
        fprintf('[2] added "To Host File log" (pbc_log_h.mat / pbc_log). Open it once and check the two fields.\n');
    catch err
        warning('PBC:toHostFile', ['Could not add the QUARC To Host File block (%s).\n' ...
            'Add it by hand: quarc_library > Sinks > To Host File, connect "Log signals", ' ...
            'file pbc_log_h.mat, variable pbc_log.'], err.message);
    end
else
    addb('simulink/Sinks/To Workspace', 'To Workspace log', [x0+260 y0+110 x0+400 y0+150], ...
         'VariableName', 'pbc_log', 'SaveFormat', 'Array', 'SampleTime', 'Ts');
    add_line(dst, 'Log signals/1', 'To Workspace log/1', 'autorouting', 'on');
    fprintf('[2] QUARC not installed here: added "To Workspace log" (variable pbc_log) instead of To Host File.\n');
end

%% 3. save (+ R2021a export)
save_system(dst, dstFile);
fprintf('[3] saved %s\n', dstFile);
if ~verLessThan('matlab', '9.11')   % newer than R2021a (9.10)
    expFile = fullfile(dstDir, [dst '_R2021a.slx']);
    save_system(dst, expFile, 'ExportToVersion', 'R2021a');
    load_system(dstFile);           % save_system with export switches the open name
    fprintf('[3] exported %s for the laboratory machines\n', expFile);
end
end

function p = findBlock(model, type, param, value)
h = find_system(model, 'SearchDepth', 1, 'BlockType', type, param, value);
if isempty(h), error('No %s block with %s = %s in %s.', type, param, value, model); end
p = h{1};
end

function s = stripModel(path, model)
s = path(numel(model)+2:end);
end

function setIfPresent(block, names, value)
dp = fieldnames(get_param(block, 'DialogParameters'));
for k = 1:numel(names)
    if any(strcmp(dp, names{k}))
        set_param(block, names{k}, value); return;
    end
end
warning('%s: no parameter among {%s}; dialog has: %s', block, strjoin(names, ','), strjoin(dp', ', '));
end
