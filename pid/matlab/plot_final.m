function fig = plot_final(P, out, M, ttl, tag)
%PLOT_FINAL  Desired vs actual position, tracking error and control effort.
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 900 760]);
c = pid_colors();
ax1 = subplot(3, 1, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
stairs(ax1, out.t, out.ref_deg, '--', 'Color', [0.2 0.2 0.2], 'LineWidth', 1.6);
plot(ax1, out.t, out.pos_deg, '-', 'Color', c(5, :), 'LineWidth', 2);
ylabel(ax1, 'Angle (deg)');
legend(ax1, {'Desired position (setpoint)', 'Actual position (pot)'}, 'Location', 'southeast');
title(ax1, sprintf('%s - %s  [%s]', P.name, ttl, tag));
if ~isempty(M)
    s = sprintf('t_r = %.2f s   t_s(5%%) = %s   M_p = %.1f %%   e_{ss} = %.2f deg   RMSE = %.2f deg', ...
        M.rise_s, fmt_ts(M.settling_s), M.overshoot_pct, M.ess_deg, M.rmse_deg);
    text(ax1, 0.02, 0.92, s, 'Units', 'normalized', 'FontSize', 8, 'BackgroundColor', 'w', 'EdgeColor', [0.7 0.7 0.7]);
end
ax2 = subplot(3, 1, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
plot(ax2, out.t, out.ref_deg - out.pos_deg, '-', 'Color', c(1, :), 'LineWidth', 1.4);
plot(ax2, out.t([1 end]), [0 0], 'k-', 'LineWidth', 0.5);
ylabel(ax2, 'Tracking error e = r - y (deg)');
ax3 = subplot(3, 1, 3); hold(ax3, 'on'); grid(ax3, 'on'); box(ax3, 'on');
stairs(ax3, out.t, out.pwm, '-', 'Color', c(6, :), 'LineWidth', 1.2);
ylabel(ax3, 'PWM command (0-255)'); xlabel(ax3, 'Time (s)'); ylim(ax3, [-270 270]);
for a = [ax1 ax2 ax3], xlim(a, [out.t(1) out.t(end)]); end
end

function s = fmt_ts(x)
if isnan(x), s = 'not settled'; else, s = sprintf('%.2f s', x); end
end
