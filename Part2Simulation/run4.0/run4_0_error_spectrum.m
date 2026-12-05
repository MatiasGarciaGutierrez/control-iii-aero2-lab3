%RUN4_0_ERROR_SPECTRUM  Run 4.0: amplitude spectrum (0-2 Hz) of the yaw and pitch tracking
%  error e = q* - q, AERO 2 vs simulation, over 10-60 s (start transient left out), 0.02 Hz bins.
%  Writes report/images/part2_run4.0_spectrum.png in the dark scope style of the Part II figures.
here = fileparts(mfilename('fullpath'));  root = fileparts(here);  addpath(root);
hwfig = fullfile(root, '..', 'Part2HardwareRun', 'output_figures', 'run4.0-sinewavetracking.fig');
out   = fullfile(root, '..', 'report', 'images', 'part2_run4.0_spectrum.png');

[ref, hw] = read_hw_fig(hwfig);
S = load(fullfile(here, 'run4.0_sim.mat'), 'ref', 'sim');

win = [10 60];  Ts = 0.002;  fmax = 2;
[fH, AH] = errSpectrum(hw.t, ref.q - hw.q, win, Ts);
[fS, AS] = errSpectrum(S.sim.t, S.ref.q - S.sim.q, win, Ts);

bg = [0.157 0.157 0.157];  gridc = [0.69 0.69 0.69];
blue = [0.075 0.62 1];  orange = [1 0.5 0.1];  markc = [0.85 0.85 0.85];
f = figure('Color', bg, 'Position', [80 80 640 420], 'InvertHardcopy', 'off');
try, f.Theme = 'dark'; catch, end %#ok<CTCH>
tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
lab = {'yaw error |E_\psi| [rad]', 'pitch error |E_\theta| [rad]'};
for a = 1:2
    ax = nexttile(tl);  hold(ax, 'on');
    set(ax, 'Color', 'k', 'XColor', gridc, 'YColor', gridc, 'GridColor', gridc, 'GridAlpha', 0.4, ...
        'XGrid', 'on', 'YGrid', 'on', 'Box', 'on', 'FontSize', 10, 'Layer', 'top');
    mH = fH <= fmax;  mS = fS <= fmax;
    ytop = 1.12*max([AH(mH, a); AS(mS, a)]);
    for fm = [0.2 1.1]
        plot(ax, [fm fm], [0 ytop], '--', 'Color', markc, 'LineWidth', 0.8, 'HandleVisibility', 'off');
        if a == 1
            text(ax, fm + 0.03, 0.93*ytop, sprintf('%.1f Hz', fm), 'Color', markc, 'FontSize', 9, ...
                 'VerticalAlignment', 'top');
        end
    end
    hH = plot(ax, fH(mH), AH(mH, a), 'Color', blue, 'LineWidth', 1);
    hS = plot(ax, fS(mS), AS(mS, a), 'Color', orange, 'LineWidth', 1);
    xlim(ax, [0 fmax]);  ylim(ax, [0 ytop]);
    ylabel(ax, lab{a}, 'Color', gridc);
    if a == 2, xlabel(ax, 'frequency [Hz]', 'Color', gridc); end
    if a == 1
        lg = legend(ax, [hH hS], {'AERO 2', 'simulation'}, 'TextColor', [1 1 1], ...
                    'Color', [0.1 0.1 0.1], 'EdgeColor', gridc, 'FontSize', 9, 'Location', 'northeast');
    end
end
exportgraphics(f, out, 'Resolution', 200, 'BackgroundColor', 'current');

% numbers for the text check: amplitude of the error lines
for a = 1:2
    pk = @(fr, A, f0) max(A(abs(fr - f0) < 0.011, a));
    fprintf('axis %d: AERO 2 |E| 0.2 Hz %.4f, 1.1 Hz %.4f | simulation 0.2 Hz %.4f, 1.1 Hz %.4f rad\n', ...
            a, pk(fH, AH, 0.2), pk(fH, AH, 1.1), pk(fS, AS, 0.2), pk(fS, AS, 1.1));
end

function [fr, A] = errSpectrum(t, e, win, Ts)
% one-sided amplitude spectrum (rad) of e on the window; 50 s = 10 periods of 0.2 Hz, so the
% 0.02 Hz bins hold 0.2 Hz and 1.1 Hz exactly (no zero padding, no leakage of the 0.2 Hz line)
m = t >= win(1) & t < win(2);  e = e(m, :);  e = e - mean(e, 1);
N = size(e, 1);
X = abs(fft(e))*2/N;  fr = (0:N-1)'/(N*Ts);
k = fr <= 1/(2*Ts);  fr = fr(k);  A = X(k, :);
end
