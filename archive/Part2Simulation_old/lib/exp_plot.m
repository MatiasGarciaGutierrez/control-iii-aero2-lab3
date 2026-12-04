function f = exp_plot(runs, ttl, varargin)
%EXP_PLOT  Overlay the runs of one experiment: yaw and pitch (reference dashed), main and
%   tail voltage.  Same layout as the two scopes of the model, so the lab-day traces can be
%   compared with these directly.
%
%   f = exp_plot(runs, 'title')
%   f = exp_plot(runs, 'title', 'zoom', [20 24])    % adds two panels with the voltages zoomed in
%   f = exp_plot(runs, 'title', 'errors', true)     % rows 1-2 show the tracking errors instead

p = inputParser;
p.addParameter('zoom', [], @isnumeric);
p.addParameter('errors', false, @islogical);
p.parse(varargin{:});
z  = p.Results.zoom;
nz = ~isempty(z);
rows = 4 + 2*nz;

f = figure('Color', 'w', 'Name', ttl, 'NumberTitle', 'off', 'Position', [60 40 1050 170*rows + 80]);
try, f.Theme = 'light'; catch, end %#ok<CTCH>
co = lines(numel(runs));
lbl = {runs.label};
ax = gobjects(rows, 1);

for a = 1:2
    ax(a) = subplot(rows, 1, a); hold on; grid on;
    if p.Results.errors
        for k = 1:numel(runs), plot(runs(k).t, runs(k).e(:, a), 'Color', co(k, :)); end
        leg = lbl;
    else
        plot(runs(1).t, runs(1).ref(:, a), 'k--');
        for k = 1:numel(runs), plot(runs(k).t, runs(k).q(:, a), 'Color', co(k, :)); end
        leg = [{'reference'}, lbl];
    end
    if a == 1
        ylabel(iff(p.Results.errors, 'yaw error [rad]', 'yaw \psi [rad]'));
        title(ttl, 'Interpreter', 'none');
        legend(leg, 'Location', 'best', 'Interpreter', 'none');
    else
        ylabel(iff(p.Results.errors, 'pitch error [rad]', 'pitch \theta [rad]'));
    end
end
vl = {'V_{main} [V]', 'V_{tail} [V]'};
for a = 1:2
    ax(2+a) = subplot(rows, 1, 2+a); hold on; grid on;
    for k = 1:numel(runs), plot(runs(k).t, runs(k).V(:, a), 'Color', co(k, :)); end
    ylabel(vl{a}); ylim([-26 26]);
    yline(24, ':', 'Color', [0.5 0.5 0.5]); yline(-24, ':', 'Color', [0.5 0.5 0.5]);
end
xlabel(ax(4), 't [s]');
linkaxes(ax(1:4), 'x');
xlim(ax(1), [runs(1).t(1) runs(1).t(end)]);

if nz
    for a = 1:2
        ax(4+a) = subplot(rows, 1, 4+a); hold on; grid on;
        for k = 1:numel(runs), plot(runs(k).t, runs(k).V(:, a), 'Color', co(k, :)); end
        ylabel([vl{a} ' zoom']); xlim(z);
        if a == 1, title(sprintf('zoom %g - %g s: the fast part of the voltage is the Kd term amplifying encoder noise', z), 'FontWeight', 'normal'); end
    end
    xlabel(ax(6), 't [s]');
    linkaxes(ax(5:6), 'x');
end
end

function s = iff(c, a, b)
if c, s = a; else, s = b; end
end
