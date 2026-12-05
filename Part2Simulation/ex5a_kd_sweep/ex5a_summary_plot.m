%EX5A_SUMMARY_PLOT  Ex. 5(a) summary: RMS tracking error (left) and time at +-24 V (right)
%   against the K_d factor, from ex5a_results.mat (written by ex5a_kd_sweep.m).
%   Output: report/images/part2_ex5a_summary.png, in the dark scope style of the Part II figures.

here = fileparts(mfilename('fullpath'));
S = load(fullfile(here, 'ex5a_results.mat'), 'R');  R = S.R;
fac = [R.fac];
rmsE = reshape([R.rms], 2, []).';          % N x 2, [yaw pitch]
sat  = [R.pctSat];

bg = [0.157 0.157 0.157]; gridc = [0.69 0.69 0.69];
blue = [0.075 0.62 1]; orange = [1 0.5 0.1]; grey = [0.85 0.85 0.85];

f = figure('Color', bg, 'Position', [80 80 640 360], 'InvertHardcopy', 'off');
try, f.Theme = 'dark'; catch, end %#ok<CTCH>
ax = axes(f); hold(ax, 'on');
set(ax, 'Color', 'k', 'XColor', gridc, 'GridColor', gridc, 'GridAlpha', 0.4, ...
    'XGrid', 'on', 'YGrid', 'on', 'Box', 'on', 'FontSize', 11, 'XScale', 'log', 'YScale', 'log');

yyaxis(ax, 'left');
h1 = plot(ax, fac, rmsE(:, 1), '-o', 'Color', blue, 'LineWidth', 1.5, 'MarkerFaceColor', blue);
h2 = plot(ax, fac, rmsE(:, 2), '-s', 'Color', orange, 'LineWidth', 1.5, 'MarkerFaceColor', orange);
ax.YColor = gridc; ax.YScale = 'log';
ylim(ax, [2e-3 5e-2]);
yticks(ax, [0.002 0.005 0.01 0.02 0.05]);
yticklabels(ax, {'0.002', '0.005', '0.01', '0.02', '0.05'});
ylabel(ax, 'RMS error [rad]', 'Color', gridc);

yyaxis(ax, 'right');
h3 = plot(ax, fac, sat, '--d', 'Color', grey, 'LineWidth', 1.5, 'MarkerFaceColor', grey);
ax.YColor = gridc; ylim(ax, [0 100]);
ylabel(ax, 'time at \pm24 V [%]', 'Color', gridc);

xlim(ax, [0.8 80]); xticks(ax, fac);
xlabel(ax, 'K_d factor', 'Color', gridc);
legend(ax, [h1 h2 h3], {'RMS yaw', 'RMS pitch', 'time at \pm24 V'}, 'Location', 'northwest', ...
       'TextColor', [1 1 1], 'Color', [0.1 0.1 0.1], 'EdgeColor', gridc, 'FontSize', 10);

out = fullfile(here, '..', '..', 'report', 'images', 'part2_ex5a_summary.png');
exportgraphics(f, out, 'Resolution', 200, 'BackgroundColor', 'current');
close(f);
