%% Question 1 - Minimal realization, pole placement, static precompensator and integral control
here = fileparts(mfilename('fullpath'));
addpath(here, fullfile(fileparts(here), 'tools'));
use_temp_cache;
if ~exist(fullfile(here, 'q1f_disturbance_comparison.slx'), 'file'), build_models(false); end
q1_params;
fprintf('\n==================== QUESTION 1 ====================\n');

%% (a) Minimal realization, controllability and observability
s = tf('s');
G = (s^2 + 11*s + 10) / ((s + 3)*(s^3 + 2*s^2 - s - 2));
fprintf('\n(a) poles of G(s): %s\n', mat2str(sort(real(pole(G))).', 4));
fprintf('    zeros of G(s): %s\n', mat2str(sort(real(zero(G))).', 4));

[num4, den4] = tfdata(G, 'v');
[A4, B4, C4] = ctrl_canon(num4, den4);
fprintf('    4th-order canonical realization: rank(Wc) = %d, rank(Wo) = %d  -> not minimal\n', ...
    rank(ctrb(A4, B4)), rank(obsv(A4, C4)));

Gmin = minreal(G, 1e-6);
[num, den] = tfdata(Gmin, 'v');
[Am, Bm, Cm] = ctrl_canon(num, den);
fprintf('    minimal G(s) = (%s) / (%s)\n', mat2str(num(find(num, 1):end)), mat2str(den));
fprintf('    realization equals q1_params: %d\n', norm(Am - A) + norm(Bm - B) + norm(Cm - C) < 1e-9);
Wc = ctrb(A, B);
Wo = obsv(A, C);
fprintf('    det(Wc) = %g, det(Wo) = %g  -> controllable and observable (minimal)\n', det(Wc), det(Wo));

%% (b) State-feedback gains by three analytic methods + MATLAB built-ins
methods = {'Bass-Gura'; 'Ackermann'; 'Controller canonical'; 'place()'; 'acker()'};
pole_sets = {p_fast, p_slow};
set_names = {'fast', 'slow'};
for i = 1:2
    p = pole_sets{i};
    Ks = [bass_gura(A, B, p); ackermann_gain(A, B, p); canonical_gain(A, B, p); ...
          place(A, B, p); acker(A, B, p)];
    fprintf('\n(b) %s poles %s\n', set_names{i}, mat2str(p, 3));
    disp(array2table(round(Ks, 4), 'VariableNames', {'k1', 'k2', 'k3'}, 'RowNames', methods));
    fprintf('    closed-loop eigenvalues: %s\n', mat2str(eig(A - B*Ks(1, :)).', 4));
end

%% (c) Closed-loop state response, fast vs. slow eigenvalues (r = 0, x(0) = [1 0 0]')
xc0 = [1; 0; 0];
t_f = linspace(0, 3, 1500)';
t_s = linspace(0, 60, 3000)';
x_f = initial(ss(A - B*K_fast, B, eye(3), 0), xc0, t_f);
x_s = initial(ss(A - B*K_slow, B, eye(3), 0), xc0, t_s);
u_f = -x_f * K_fast.';
u_s = -x_s * K_slow.';

ts = @(x, t) arrayfun(@(k) settling_time(t, x(:, k)), 1:3);
cmp = [ts(x_f, t_f) max(abs(u_f)) max(abs(x_f(:, 2:3)));
       ts(x_s, t_s) max(abs(u_s)) max(abs(x_s(:, 2:3)))];
fprintf('\n(c) state response from x(0) = [1 0 0]''\n');
disp(array2table(round(cmp, 3), 'RowNames', {'Fast', 'Slow'}, ...
    'VariableNames', {'Ts_x1', 'Ts_x2', 'Ts_x3', 'max_u', 'max_x2', 'max_x3'}));

fig = new_figure('Q1c states', 18, 14);
tl = tiledlayout(fig, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
for k = 1:3
    nexttile(tl); plot(t_f, x_f(:, k), 'Color', [0 0.45 0.74]);
    ylabel(sprintf('$x_%d$', k));
    if k == 1, title('Fast poles $\{-5\pm 2j,\,-12\}$'); end
    if k == 3, xlabel('Time (s)'); end
    nexttile(tl); plot(t_s, x_s(:, k), 'Color', [0.85 0.33 0.10]);
    if k == 1, title('Slow poles $\{-0.1,\,-1\pm 0.5j\}$'); end
    if k == 3, xlabel('Time (s)'); end
end
save_fig(fig, 'q1c_states');

fig = new_figure('Q1c control', 18, 6);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
nexttile(tl); plot(t_f, u_f, 'Color', [0 0.45 0.74]); xlabel('Time (s)'); ylabel('$u(t)$'); title('Fast poles');
nexttile(tl); plot(t_s, u_s, 'Color', [0.85 0.33 0.10]); xlabel('Time (s)'); title('Slow poles');
save_fig(fig, 'q1c_control');

%% (d) Static precompensator, poles {-1,-2,-3}
fprintf('\n(d) K = %s,  N = 1/G_cl(0) = %.4f\n', mat2str(K_d, 4), N_d);
out_d = sim('q1d_static_precompensator');
t_d_sim = out_d.tout;  y_d = out_d.y;  x_d = out_d.x;

%% (e) Integral control, poles {-4,-2,-1+j,-1-j}
fprintf('(e) K = %s,  Ki = %.4f\n', mat2str(K_e, 4), Ki_e);
fprintf('    augmented closed-loop eigenvalues: %s\n', mat2str(eig(Aa - Ba*Ka).', 4));
out_e = sim('q1e_integral_control');
t_e_sim = out_e.tout;  y_e = out_e.y;  x_e = out_e.x;

info_d = stepinfo(y_d, t_d_sim, 1);
info_e = stepinfo(y_e, t_e_sim, 1);
perf = [info_d.RiseTime info_d.SettlingTime info_d.Overshoot abs(1 - y_d(end));
        info_e.RiseTime info_e.SettlingTime info_e.Overshoot abs(1 - y_e(end))];
disp(array2table(round(perf, 4), 'RowNames', {'Static precomp. (d)', 'Integral (e)'}, ...
    'VariableNames', {'RiseTime', 'SettlingTime', 'Overshoot_pct', 'SteadyStateError'}));

plot_tracking('Q1d', t_d_sim, y_d, x_d, 'q1d_response');
plot_tracking('Q1e', t_e_sim, y_e, x_e, 'q1e_response');

%% (f) Disturbance rejection (input step disturbance of size d_amp at t = t_d)
out_f = sim('q1f_disturbance_comparison');
t_f_sim = out_f.tout;  y_cmp = out_f.y_cmp;
Gd_static = dcgain(ss(A - B*K_d, B, C, 0));
after = t_f_sim > t_d;
dev = max(abs(y_cmp(after, :) - 1));
fprintf('\n(f) disturbance d = %g at t = %g s\n', d_amp, t_d);
fprintf('    static : predicted offset = %.4f, simulated y(end) = %.4f\n', d_amp*Gd_static, y_cmp(end, 1));
fprintf('    integral: peak deviation = %.4f, simulated y(end) = %.4f\n', dev(2), y_cmp(end, 2));

fig = new_figure('Q1f', 18, 8);
plot(t_f_sim, y_cmp(:, 1), 'Color', [0.85 0.33 0.10]); hold on;
plot(t_f_sim, y_cmp(:, 2), 'Color', [0 0.45 0.74]);
plot(t_f_sim, r_amp*(t_f_sim >= t_r), 'k--', 'LineWidth', 1);
xline(t_d, ':', 'disturbance', 'Interpreter', 'latex', 'LabelVerticalAlignment', 'bottom');
xlabel('Time (s)'); ylabel('$y(t)$');
legend('Static precompensator (d)', 'Integral control (e)', 'Reference', 'Location', 'southeast');
save_fig(fig, 'q1f_disturbance');

%% ---------------------------------------------------------------- local functions
function Ts = settling_time(t, x)
% 2 % settling time of a response decaying to zero
k = find(abs(x) > 0.02*max(abs(x)), 1, 'last');
Ts = t(min(k + 1, numel(t)));
end

function plot_tracking(name, t, y, x, file)
fig = new_figure(name, 18, 9);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
nexttile(tl);
plot(t, y, 'Color', [0 0.45 0.74]); hold on; plot(t, ones(size(t)), 'k--', 'LineWidth', 1);
xlabel('Time (s)'); ylabel('$y(t)$'); legend('$y$', '$r$', 'Location', 'southeast'); title('Output');
nexttile(tl);
plot(t, x);
xlabel('Time (s)'); legend('$x_1$', '$x_2$', '$x_3$', 'Location', 'northeast'); title('States');
save_fig(fig, file);
end
