function fig = plot_family(P, C, outs, ttl, tag, opts)
%PLOT_FAMILY  Overlay of several responses + reference, with the PWM below.
%   opts: .xlim, .show_pwm (default true)
if nargin < 6, opts = struct(); end
if ~isfield(opts, 'show_pwm'), opts.show_pwm = true; end
cols = pid_colors();
% the final controller is always drawn in blue (colour 5); the others skip it
order = [1 2 3 4 6 7 1 2 3];
ci = zeros(1, numel(outs)); kk = 0;
for i = 1:numel(outs)
    if isfield(C(i), 'final') && C(i).final, ci(i) = 5; else, kk = kk + 1; ci(i) = order(kk); end
end

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 900 680]);
if opts.show_pwm, ax1 = subplot(3, 1, [1 2]); else, ax1 = axes(); end
hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
h = zeros(1, numel(outs) + 1);
h(1) = stairs(ax1, outs{1}.t, outs{1}.ref_deg, '--', 'Color', [0.2 0.2 0.2], 'LineWidth', 1.6);
for i = 1:numel(outs)
    lw = 1.3; if isfield(C(i), 'final') && C(i).final, lw = 2.6; end
        h(i + 1) = plot(ax1, outs{i}.t, outs{i}.pos_deg, '-', 'Color', cols(ci(i), :), 'LineWidth', lw);
end
ylabel(ax1, [P.name ' angle (deg)']);
title(ax1, sprintf('%s - %s  [%s]', P.name, ttl, tag));
labels = [{'Reference (setpoint)'}, cellfun(@(o) o.label, outs, 'UniformOutput', false)];
legend(ax1, h, labels, 'Location', 'southeast', 'FontSize', 8);
if isfield(opts, 'xlim'), xlim(ax1, opts.xlim); end
if isfield(opts, 'ylim'), ylim(ax1, opts.ylim); end

if opts.show_pwm
    ax2 = subplot(3, 1, 3); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
    for i = 1:numel(outs)
        lw = 1.0; if isfield(C(i), 'final') && C(i).final, lw = 2.0; end
        stairs(ax2, outs{i}.t, outs{i}.pwm, '-', 'Color', cols(ci(i), :), 'LineWidth', lw);
    end
    ylabel(ax2, 'PWM command (0-255)'); xlabel(ax2, 'Time (s)');
    ylim(ax2, [-270 270]);
    if isfield(opts, 'xlim'), xlim(ax2, opts.xlim); end
else
    xlabel(ax1, 'Time (s)');
end
end
