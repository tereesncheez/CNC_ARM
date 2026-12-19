function process_experiments(datadir)
%PROCESS_EXPERIMENTS  Figures and tables from the REAL logs of python/registrar_pid.py.
%
%   process_experiments            reads ../datos/*.csv
%   process_experiments(folder)    reads folder/*.csv
%
%   For each joint and group (compare, kp, kd, ki, final, openloop) it writes
%     ../figures/exp_<joint>_<group>.png/.pdf       (tag EXPERIMENT)
%     ../tables/exp_<joint>_<group>.csv/.md
%   'openloop' files give the identification of the motor (dead zone, speed per
%   PWM, time constant) in ../tables/exp_<joint>_identification.md.
%   Repetitions of the same label (_r1, _r2...) are all plotted and the table
%   reports the mean of the indicators.

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
if nargin < 1, datadir = fullfile(here, '..', 'datos'); end
figdir = fullfile(here, '..', 'figures');
tabdir = fullfile(here, '..', 'tables');
files = dir(fullfile(datadir, '*.csv'));
if isempty(files)
    fprintf('No CSV files in %s. Run python/registrar_pid.py on the robot first.\n', datadir);
    return;
end
if ~exist(tabdir, 'dir'), mkdir(tabdir); end
J = params_joints();
E = {};
for i = 1:numel(files)
    E{end + 1} = read_log(fullfile(datadir, files(i).name)); %#ok<AGROW>
end
joints = {'shoulder', 'elbow'};
groups = {'compare', 'kp', 'kd', 'ki', 'final', 'openloop'};
for j = 1:2
    P = J(j);
    for g = 1:numel(groups)
        sel = E(cellfun(@(e) strcmp(e.meta.joint, joints{j}) && strcmp(e.meta.group, groups{g}), E));
        if isempty(sel), continue; end
        switch groups{g}
            case 'openloop'
                identify(P, sel, figdir, tabdir, joints{j});
            case 'final'
                for k = 1:numel(sel)
                    o = sel{k};
                    fig = plot_final(P, o, [], 'Final controller as deployed (brazo\_repo.ino, 20 Hz telemetry)', 'EXPERIMENT');
                    save_fig(fig, figdir, sprintf('exp_%s_final_%d', joints{j}, k));
                    seg_table(P, o, tabdir, sprintf('exp_%s_final_%d', joints{j}, k));
                end
            otherwise
                labels = unique(cellfun(@(e) e.meta.label, sel, 'UniformOutput', false));
                outs = {}; C = struct('label', {}, 'src', {}, 'Kp', {}, 'Ki', {}, 'Kd', {}, 'minPWM', {}, 'final', {});
                Ms = {};
                for L = 1:numel(labels)
                    reps = sel(cellfun(@(e) strcmp(e.meta.label, labels{L}), sel));
                    Mr = {};
                    for r = 1:numel(reps)
                        o = reps{r};
                        o.label = labels{L};
                        if numel(reps) > 1, o.label = sprintf('%s (rep %d)', labels{L}, r); end
                        outs{end + 1} = o; %#ok<AGROW>
                        Mr{end + 1} = step_metrics(o.t, o.ref_deg, o.pos_deg, o.pwm, o.t_step); %#ok<AGROW>
                    end
                    m = reps{1}.meta;
                    c.label = labels{L}; c.src = 'experiment'; c.Kp = m.kp; c.Ki = m.ki; c.Kd = m.kd;
                    c.minPWM = m.minpwm; c.final = ~isempty(strfind(labels{L}, 'Final')) || ...
                        (abs(m.kp - P.Kp) < 1e-9 && abs(m.kd - P.Kd) < 1e-9 && m.minpwm == P.minPWM && m.ki == 0);
                    C(end + 1) = c; %#ok<AGROW>
                    Ms{end + 1} = mean_metrics(Mr); %#ok<AGROW>
                end
                Cp = repmat(C(1), 1, numel(outs));
                for k = 1:numel(outs)
                    idx = find(strcmp({C.label}, strtok_rep(outs{k}.label)), 1);
                    if isempty(idx), idx = 1; end
                    Cp(k) = C(idx);
                end
                tmax = max(cellfun(@(o) o.t(end), outs));
                fig = plot_family(P, Cp, outs, ['Measured step responses: ' groups{g}], 'EXPERIMENT', struct('xlim', [0 tmax]));
                save_fig(fig, figdir, sprintf('exp_%s_%s', joints{j}, groups{g}));
                write_metrics_table(tabdir, sprintf('exp_%s_%s', joints{j}, groups{g}), ...
                    sprintf('%s - measured, group %s (mean of repetitions)', P.name, groups{g}), C, Ms, 'EXPERIMENT');
        end
    end
end
fprintf('Experimental figures in %s, tables in %s\n', figdir, tabdir);
end

% ----------------------------------------------------------------------
function e = read_log(fn)
f = fopen(fn, 'r');
h = fgetl(f); fgetl(f);
fclose(f);
e.meta = struct('joint', '', 'group', '', 'label', '', 'kp', NaN, 'ki', 0, 'kd', NaN, 'minpwm', NaN, 't_step', 0.2);
parts = regexp(strtrim(h(2:end)), ';\s*', 'split');
for i = 1:numel(parts)
    kv = regexp(parts{i}, '=', 'split', 'once');
    if numel(kv) < 2, continue; end
    k = strtrim(kv{1}); v = strtrim(kv{2});
    x = str2double(v);
    if ~isnan(x) && any(strcmp(k, {'kp', 'ki', 'kd', 'minpwm', 'maxpwm', 't_step', 'pwm', 'rep', 'hold_s', 'start_deg', 'target_deg'}))
        e.meta.(k) = x;
    else
        e.meta.(k) = v;
    end
end
D = dlmread(fn, ',', 2, 0);
e.t = D(:, 1); e.ref_counts = D(:, 2); e.pos_counts = D(:, 3); e.u = D(:, 4);
e.pwm = D(:, 5); e.ref_deg = D(:, 6); e.pos_deg = D(:, 7);
e.t_step = e.meta.t_step; e.label = e.meta.label; e.file = fn;
end

function s = strtok_rep(lab)
k = strfind(lab, ' (rep ');
if isempty(k), s = lab; else, s = lab(1:k(1) - 1); end
end

function M = mean_metrics(Mr)
M = Mr{1};
fn = fieldnames(M);
for i = 1:numel(fn)
    v = cellfun(@(m) m.(fn{i}), Mr);
    M.(fn{i}) = mean(v);
end
end

function seg_table(P, o, tabdir, name)
% one row of indicators per commanded point of a sequence
ch = [1; find(abs(diff(o.ref_deg)) > 0.05) + 1; numel(o.t) + 1];
C = struct('label', {}, 'src', {}, 'Kp', {}, 'Ki', {}, 'Kd', {}, 'minPWM', {}, 'final', {}); Ms = {};
for k = 2:numel(ch) - 1
    a = max(ch(k) - 5, 1); b = ch(k + 1) - 1;
    if abs(o.ref_deg(ch(k)) - o.ref_deg(ch(k) - 1)) < 1, continue; end   % not a real move
    Mk = step_metrics(o.t(a:b), o.ref_deg(a:b), o.pos_deg(a:b), o.pwm(a:b), o.t(ch(k)));
    c.label = sprintf('Move %d: %.1f -> %.1f deg', k - 1, o.ref_deg(ch(k) - 1), o.ref_deg(ch(k)));
    c.src = 'experiment'; c.Kp = P.Kp; c.Ki = 0; c.Kd = P.Kd; c.minPWM = P.minPWM; c.final = true;
    C(end + 1) = c; Ms{end + 1} = Mk; %#ok<AGROW>
end
if ~isempty(Ms)
    write_metrics_table(tabdir, name, [P.name ' - final controller, measured sequence'], C, Ms, 'EXPERIMENT');
end
end

function identify(P, sel, figdir, tabdir, jn)
% speed of each open-loop step = slope of a line fitted to the last 60 % of the
% run; tau = time to reach 63 % of that speed (from a smoothed derivative)
pw = []; vel = []; taus = [];
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1000 420]);
c = pid_colors();
subplot(1, 2, 1); hold on; grid on; box on;
for k = 1:numel(sel)
    o = sel{k};
    m = o.t >= o.t_step;
    t = o.t(m) - o.t_step; y = o.pos_deg(m);
    plot(t, y - y(1), '-', 'Color', c(mod(k - 1, 6) + 1, :));
    n = numel(t); if n < 6, continue; end
    w = round(0.4 * n):n;
    pf = polyfit(t(w), y(w), 1);
    pw(end + 1) = o.meta.pwm; vel(end + 1) = pf(1); %#ok<AGROW>
    ys = filter(ones(1, 5) / 5, 1, y); vs = [0; diff(ys) ./ diff(t)];
    i63 = find(abs(vs) >= 0.632 * abs(pf(1)), 1);
    if isempty(i63), taus(end + 1) = NaN; else, taus(end + 1) = t(i63); end %#ok<AGROW>
end
xlabel('Time since PWM step (s)'); ylabel('\Delta angle (deg)');
title(sprintf('%s - open-loop PWM steps  [EXPERIMENT]', P.name));
subplot(1, 2, 2); hold on; grid on; box on;
plot(pw, vel, 'o', 'Color', c(5, :), 'MarkerFaceColor', c(5, :));
f = fopen(fullfile(tabdir, sprintf('exp_%s_identification.md', jn)), 'w');
fprintf(f, '### %s - identification from open-loop PWM steps  [EXPERIMENT]\n\n| PWM | speed (deg/s) | tau (s) |\n|---|---|---|\n', P.name);
for k = 1:numel(pw), fprintf(f, '| %d | %.2f | %.3f |\n', pw(k), vel(k), taus(k)); end
for sgn = [1 -1]
    s = sign(pw) == sgn & abs(vel) > 0.5;
    if sum(s) >= 2
        q = polyfit(abs(pw(s)), abs(vel(s)), 1);      % |v| = q1 (|pwm| - dz)
        dz = -q(2) / q(1); v255 = polyval(q, 255);
        xx = linspace(dz, 255, 20); plot(sgn * xx, sgn * polyval(q, xx), '-', 'Color', c(1, :));
        if sgn > 0, nm = 'up (+PWM, pot counts increase)'; else, nm = 'down (-PWM)'; end
        fprintf(f, '\nDirection %s: dead zone = %.0f PWM, speed at 255 = %.1f deg/s (linear fit)\n', nm, dz, v255);
    end
end
fprintf(f, '\nMedian tau = %.3f s.\n', median(taus(~isnan(taus))));
fprintf(f, 'Note: for the elbow, +PWM moves the joint DOWN in degrees (pot reversed); swap up/down accordingly.\n');
fclose(f);
xlabel('PWM command'); ylabel('Steady speed (deg/s)');
title('Speed vs PWM: dead zone and gain  [EXPERIMENT]');
save_fig(fig, figdir, sprintf('exp_%s_identification', jn));
end
