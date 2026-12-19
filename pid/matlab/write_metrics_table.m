function write_metrics_table(folder, name, ttl, C, Ms, tag)
%WRITE_METRICS_TABLE  Save the indicators of one comparison as CSV and Markdown.
if ~exist(folder, 'dir'), mkdir(folder); end
hdr = {'Configuration', 'Source', 'Kp', 'Ki', 'Kd', 'minPWM', 'Rise time (s)', 'Settling time (s)', ...
       'Overshoot (%)', 'Steady-state error (deg)', 'Max abs(e) after 90% (deg)', 'RMSE (deg)', ...
       'IAE (deg*s)', 'Mean abs(PWM)', 'RMS PWM', 'Direction reversals', 'Final p-p oscillation (deg)'};
f = fopen(fullfile(folder, [name '.csv']), 'w');
fprintf(f, '%s\n', strjoin(hdr, ','));
m = fopen(fullfile(folder, [name '.md']), 'w');
fprintf(m, '### %s  [%s]\n\n', ttl, tag);
fprintf(m, '| %s |\n|%s\n', strjoin(hdr, ' | '), repmat('---|', 1, numel(hdr)));
for i = 1:numel(Ms)
    M = Ms{i};
    lab = strrep(strrep(C(i).label, '\_', '_'), ',', ';');
    v = {lab, C(i).src, num(C(i).Kp), num(C(i).Ki), num(C(i).Kd), num(C(i).minPWM), ...
         num(M.rise_s), num(M.settling_s), num(M.overshoot_pct), num(M.ess_deg), num(M.emax_deg), ...
         num(M.rmse_deg), num(M.iae), num(M.pwm_mean), num(M.pwm_rms), num(M.reversals), num(M.p2p_tail_deg)};
    fprintf(f, '%s\n', strjoin(v, ','));
    fprintf(m, '| %s |\n', strjoin(v, ' | '));
end
fprintf(m, '\nNaN = not reached / never settled. Settling band = +-5 %% of the step. Steady-state error = mean(y - r) over the last 0.5 s (negative = stops short).\n');
fclose(f); fclose(m);
end

function s = num(x)
if isnan(x), s = 'NaN'; elseif abs(x - round(x)) < 1e-9, s = sprintf('%d', round(x)); else, s = sprintf('%.2f', x); end
end
