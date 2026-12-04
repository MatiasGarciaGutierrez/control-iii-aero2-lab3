function [ref, hw] = read_hw_fig(figfile)
%READ_HW_FIG  Read a hardware scope print ("Position (rad)", Print to figure) of the AERO 2.
%   [ref, hw] = read_hw_fig(figfile)
%   ref.t (N x 1), ref.q (N x 2) = recorded reference [yaw pitch]
%   hw.t, hw.q (N x 2) = measured [yaw pitch], hw.label = 'AERO 2'
%   The traces are Stair objects: System/1 = yaw, System/4 = pitch,
%   From Workspace = yaw reference (U_v), From Workspace1 = pitch reference (U_h).

ws = warning('off', 'all');                    % openfig: harmless proplistener warnings
f = openfig(figfile, 'invisible');
cleanup = onCleanup(@() finish(f, ws));
s = findall(f, 'Type', 'stair');               % findobj misses them

names = {'From Workspace', 'System/1', 'From Workspace1', 'System/4'};
d = cell(1, 4);
t = [];
for k = 1:4
    h = s(strcmp({s.DisplayName}, names{k}));
    assert(~isempty(h), 'read_hw_fig:trace', '%s: trace "%s" not found', figfile, names{k});
    d{k} = h(1).YData(:);
    if isempty(t), t = h(1).XData(:); end
    assert(numel(d{k}) == numel(t), 'read_hw_fig:len', 'traces of different length in %s', figfile);
end

ref = struct('t', t, 'q', [d{1} d{3}]);
hw  = struct('t', t, 'q', [d{2} d{4}], 'label', 'AERO 2');
end

function finish(f, ws)
close(f);
warning(ws);
end
