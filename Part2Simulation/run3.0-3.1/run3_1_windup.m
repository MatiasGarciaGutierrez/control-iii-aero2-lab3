%RUN3_1_WINDUP  Run 3.1 (Kp = 2.5, Kd = 2, Ki = 1): integral windup on the device.
%  Top: the pitch integral term Ki*int(e) and the pitch request Kp*e + Ki*int(e), computed from
%  the measured pitch error, with the 1.37 N m rotor limit (24 V, Ex. 5(a)).
%  Bottom: the measured yaw error. Marks at 3.66 s (pitch held) and 7.5 s (yaw leaves).
%  Writes report/images/part2_run3.1_windup.png in the dark scope style of the Part II figures.
here = fileparts(mfilename('fullpath'));  root = fileparts(here);  addpath(root);
hwfig = fullfile(root, '..', 'Part2HardwareRun', 'output_figures', 'run3.1-WithKiOn.fig');
out   = fullfile(root, '..', 'report', 'images', 'part2_run3.1_windup.png');
Kp = 2.5;  Ki = 1;  tauMax = 1.37;  tHeld = 3.66;  tYaw = 7.5;

[ref, hw] = read_hw_fig(hwfig);
k = 1:numel(hw.t) - 1;  t = hw.t(k);                 % last sample = stop
e = ref.q(k, :) - hw.q(k, :);                        % e = q* - q, [yaw pitch]
I = Ki*cumtrapz(t, e(:, 2));                         % pitch integral term [N m]
req = Kp*e(:, 2) + I;                                % pitch request Kp e + Ki int e [N m]

bg = [0.157 0.157 0.157];  gridc = [0.69 0.69 0.69];
blue = [0.075 0.62 1];  lblue = [0.6 0.85 1];  markc = [0.85 0.85 0.85];  limc = [1 0.3 0.3];
f = figure('Color', bg, 'Position', [80 80 640 420], 'InvertHardcopy', 'off');
try, f.Theme = 'dark'; catch, end %#ok<CTCH>
tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile(tl);  hold(ax1, 'on');  styleAx(ax1, gridc);
yl1 = [-0.3 5];
marks(ax1, [tHeld tYaw], yl1, markc, {'pitch held 3.66 s', 'yaw leaves 7.5 s'});
plot(ax1, [0 20], [tauMax tauMax], '--', 'Color', limc, 'LineWidth', 1, 'HandleVisibility', 'off');
text(ax1, 19.7, tauMax + 0.15, 'rotor limit 1.37 N m', 'Color', limc, 'FontSize', 9, ...
     'HorizontalAlignment', 'right', 'VerticalAlignment', 'bottom');
h1 = plot(ax1, t, I, 'Color', blue, 'LineWidth', 1.2);
h2 = plot(ax1, t, req, ':', 'Color', lblue, 'LineWidth', 1);
xlim(ax1, [0 20]);  ylim(ax1, yl1);
ylabel(ax1, 'pitch torque [N m]', 'Color', gridc);
legend(ax1, [h1 h2], {'K_i\int e_\theta', 'K_p e_\theta + K_i\int e_\theta'}, 'TextColor', [1 1 1], ...
       'Color', [0.1 0.1 0.1], 'EdgeColor', gridc, 'FontSize', 9, 'Location', 'west');

ax2 = nexttile(tl);  hold(ax2, 'on');  styleAx(ax2, gridc);
yl2 = [min(e(:, 1)) max(e(:, 1))] + [-0.08 0.08];
marks(ax2, [tHeld tYaw], yl2, markc, {});
plot(ax2, t, e(:, 1), 'Color', blue, 'LineWidth', 1);
xlim(ax2, [0 20]);  ylim(ax2, yl2);
ylabel(ax2, 'yaw error e_\psi [rad]', 'Color', gridc);
xlabel(ax2, 'time [s]', 'Color', gridc);
exportgraphics(f, out, 'Resolution', 200, 'BackgroundColor', 'current');

i19 = find(t >= 19, 1);
fprintf('Ki*int(e_pitch) at %.2f s: %.2f N m; request exceeds %.2f N m at %.2f s; integral alone at %.2f s\n', ...
        t(i19), I(i19), tauMax, t(find(abs(req) > tauMax, 1)), t(find(abs(I) > tauMax, 1)));
fprintf('yaw error range %.3f .. %.3f rad\n', min(e(:, 1)), max(e(:, 1)));

function styleAx(ax, gridc)
set(ax, 'Color', 'k', 'XColor', gridc, 'YColor', gridc, 'GridColor', gridc, 'GridAlpha', 0.4, ...
    'XGrid', 'on', 'YGrid', 'on', 'Box', 'on', 'FontSize', 10, 'Layer', 'top');
end

function marks(ax, tm, yl, c, labels)
for j = 1:numel(tm)
    plot(ax, [tm(j) tm(j)], yl, '--', 'Color', c, 'LineWidth', 0.8, 'HandleVisibility', 'off');
    if ~isempty(labels)
        text(ax, tm(j) + 0.2, yl(2) - 0.04*diff(yl), labels{j}, ...
             'Color', c, 'FontSize', 9, 'VerticalAlignment', 'top');
    end
end
end
