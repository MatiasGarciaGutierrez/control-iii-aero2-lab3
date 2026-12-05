function f = scope_plot(ref, traces, varargin)
%SCOPE_PLOT  Two panels (yaw on top, pitch below) in the look of the Simulink scope
%   "Position (rad)": black axes, gray grid, yellow reference, blue measurement, stairs.
%
%   f = scope_plot(ref, traces, Name, Value, ...)
%   ref     struct: t (N x 1), q (N x 2) = [yaw pitch] reference
%   traces  struct array: t (M x 1), q (M x 2), label (char), optional color (1 x 3)
%           trace 1 is blue by default, trace 2 orange, trace 3 magenta, trace 4 green
%   Options
%     'Title'    ''      (default: no title, pure scope look)
%     'Legend'   false
%     'Disturb'  []      K x 2 [t_start t_end] in s: light-gray bands "hand disturbance"
%     'XLim'     [0 60]
%     'YLabels'  {'yaw \psi [rad]', 'pitch \theta [rad]'}
%     'YLim'     []      2 x 2 [lo hi] per panel; default = the scope's limits, widened
%                        when the data leave them
%     'File'     ''      png path, written with exportgraphics (200 dpi)
%
%   With one trace, no title and no legend the result looks like the hardware scope print.

p = inputParser;
p.addParameter('Title', '', @(s) ischar(s) || isstring(s));
p.addParameter('Legend', false, @(x) islogical(x) || isnumeric(x));
p.addParameter('Disturb', zeros(0, 2), @isnumeric);
p.addParameter('XLim', [0 60], @isnumeric);
p.addParameter('YLabels', {'yaw \psi [rad]', 'pitch \theta [rad]'}, @iscell);
p.addParameter('YLim', [], @isnumeric);
p.addParameter('File', '', @(s) ischar(s) || isstring(s));
p.parse(varargin{:});
o = p.Results;

bg     = [0.157 0.157 0.157];
gridc  = [0.69 0.69 0.69];
yellow = [1 1 0.067];
defc   = [0.075 0.62 1; 1 0.5 0.1; 1 0.3 1; 0.3 0.9 0.3];
band   = [0.85 0.85 0.85];
scopeY = [-1.22 1.25; -0.532 0.71];          % limits of the hardware scope panels

f = figure('Color', bg, 'Position', [80 80 1100 640], 'InvertHardcopy', 'off');
try, f.Theme = 'dark'; catch, end %#ok<CTCH>
tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

hRef = gobjects(1); hTr = gobjects(1, numel(traces)); hBand = gobjects(0);
for a = 1:2
    ax = nexttile(tl);
    hold(ax, 'on');
    set(ax, 'Color', 'k', 'XColor', gridc, 'YColor', gridc, 'GridColor', gridc, ...
        'GridAlpha', 0.4, 'XGrid', 'on', 'YGrid', 'on', 'Box', 'on', 'FontSize', 10, ...
        'Layer', 'top');

    % y limits: the scope's, widened to the data inside XLim
    if ~isempty(o.YLim)
        yl = o.YLim(a, :);
    else
        vals = inWin(ref.t, ref.q(:, a), o.XLim);
        for k = 1:numel(traces), vals = [vals; inWin(traces(k).t, traces(k).q(:, a), o.XLim)]; end %#ok<AGROW>
        yl = scopeY(a, :);
        if ~isempty(vals)
            m = 0.05 * diff(yl);
            yl = [min(yl(1), min(vals) - m), max(yl(2), max(vals) + m)];
        end
    end

    % hand-disturbance bands, behind the traces
    for k = 1:size(o.Disturb, 1)
        x0 = o.Disturb(k, 1); x1 = o.Disturb(k, 2);
        hb = patch(ax, [x0 x1 x1 x0], [yl(1) yl(1) yl(2) yl(2)], band, ...
                   'FaceAlpha', 0.22, 'EdgeColor', 'none');
        if a == 1, hBand(end+1) = hb; end %#ok<AGROW>
        if a == 1 && ~o.Legend
            text(ax, x1, yl(2) - 0.03*diff(yl), 'hand disturbance', 'Rotation', 90, ...
                 'HorizontalAlignment', 'right', 'VerticalAlignment', 'top', ...
                 'Color', band, 'FontSize', 7);
        end
    end

    h = stairs(ax, ref.t, ref.q(:, a), 'Color', yellow, 'LineWidth', 1);
    if a == 1, hRef = h; end
    for k = 1:numel(traces)
        c = defc(min(k, size(defc, 1)), :);
        if isfield(traces, 'color') && ~isempty(traces(k).color), c = traces(k).color; end
        h = stairs(ax, traces(k).t, traces(k).q(:, a), 'Color', c, 'LineWidth', 1);
        if a == 1, hTr(k) = h; end
    end

    xlim(ax, o.XLim); ylim(ax, yl);
    ylabel(ax, o.YLabels{a}, 'Color', gridc);
    if a == 2, xlabel(ax, 'time [s]', 'Color', gridc); end
end

if strlength(string(o.Title)) > 0
    title(tl, o.Title, 'Color', [1 1 1], 'FontSize', 11, 'FontWeight', 'normal');
end
if o.Legend
    hh = [hRef, hTr];
    ll = [{'reference'}, {traces.label}];
    if ~isempty(hBand), hh = [hh, hBand(1)]; ll = [ll, {'hand disturbance'}]; end
    lg = legend(hh, ll, 'Orientation', 'horizontal', 'TextColor', [1 1 1], ...
                'Color', [0.1 0.1 0.1], 'EdgeColor', gridc, 'FontSize', 9);
    lg.Layout.Tile = 'north';
end

if strlength(string(o.File)) > 0
    exportgraphics(f, o.File, 'Resolution', 200, 'BackgroundColor', 'current');
end
end

function v = inWin(t, y, xl)
v = y(t >= xl(1) & t <= xl(2));
v = v(isfinite(v));
end
