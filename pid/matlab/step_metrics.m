function M = step_metrics(t, ref, y, pwm, t_step, opts)
%STEP_METRICS  Performance indicators of a measured step response.
%
%   M = step_metrics(t, ref, y, pwm, t_step)
%   t, ref, y in s / deg / deg, pwm signed (0..255). The step is the change of
%   ref at t_step; y0 = mean of y in the 0.2 s before the step.
%
%   Definitions (stated in the report, same for every configuration):
%     rise time     tr  = t(90 %) - t(10 %) of the step amplitude
%     overshoot     Mp  = max(0, peak beyond the target) / |step| * 100 %
%     settling time ts  = time after the step after which |y - r| stays within
%                         +-max(5 % of |step|, opts.band_min_deg)   (NaN = never)
%     steady-state  ess = mean(y - r) over the last opts.tail s (deg, signed)
%     max |e|       emax= max |r - y| after y first reaches 90 % (overshoot,
%                         limit cycles, sagging) - not the initial step jump
%     RMSE          over the whole window after the step (includes transient)
%     IAE           integral of |e| dt after the step (deg*s)
%     effort        mean |PWM| and RMS PWM after the step, energy = sum (PWM/255)^2 dt
%     oscillation   number of motor direction reversals after 90 %, and the
%                   peak-to-peak amplitude of y in the last opts.tail s

if nargin < 6, opts = struct(); end
if ~isfield(opts, 'band_min_deg'), opts.band_min_deg = 0; end
if ~isfield(opts, 'tail'),         opts.tail = 0.5;       end

t = t(:); ref = ref(:); y = y(:); pwm = pwm(:);
pre  = t >= t_step - 0.2 & t < t_step;
post = t >= t_step;
if ~any(pre), pre = 1; end
y0 = mean(y(pre));
r1 = ref(find(post, 1));
A  = r1 - y0;
yn = (y - y0) / A;               % normalised: 0 -> 1
tp = t(post); ynp = yn(post); ep = ref(post) - y(post);

M.step_deg = A;
i10 = find(ynp >= 0.1, 1); i90 = find(ynp >= 0.9, 1);
if isempty(i10) || isempty(i90)
    M.rise_s = NaN;
else
    M.rise_s = tp(i90) - tp(i10);
end
M.overshoot_pct = max(0, max(ynp) - 1) * 100;

band = max(0.05 * abs(A), opts.band_min_deg);
out_band = abs(ep) > band;
last = find(out_band, 1, 'last');
if isempty(last)
    M.settling_s = 0;
elseif last == numel(tp)
    M.settling_s = NaN;
else
    M.settling_s = tp(last + 1) - t_step;
end
M.band_deg = band;

tail = tp >= tp(end) - opts.tail;
M.ess_deg = mean(y(post & t >= tp(end) - opts.tail) - ref(post & t >= tp(end) - opts.tail));
if isempty(i90)
    M.emax_deg = max(abs(ep));
else
    M.emax_deg = max(abs(ep(i90:end)));
end
M.rmse_deg = sqrt(mean(ep .^ 2));
dtv = [diff(tp); 0];
M.iae = sum(abs(ep) .* dtv);
pp = pwm(post);
M.pwm_mean = mean(abs(pp));
M.pwm_rms  = sqrt(mean(pp .^ 2));
M.energy   = sum((pp / 255) .^ 2 .* dtv);
if isempty(i90)
    M.reversals = NaN;
else
    s = sign(pp(i90:end)); s = s(s ~= 0);
    M.reversals = sum(abs(diff(s)) > 0);
end
yt = y(post); yt = yt(tail);
M.p2p_tail_deg = max(yt) - min(yt);
end
