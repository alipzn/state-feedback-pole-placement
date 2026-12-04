%% Question 3 - Stabilizability: state feedback for an uncontrollable plant
here = fileparts(mfilename('fullpath'));
addpath(here, fullfile(fileparts(here), 'tools'));
use_temp_cache;
if ~exist(fullfile(here, 'q3_state_feedback.slx'), 'file'), build_models(false); end
q3_params;
mdl = 'q3_state_feedback';
load_system(mdl);
fprintf('\n==================== QUESTION 3 ====================\n');

%% (b) Stability and controllability of the open-loop system
fprintf('\n(b) eig(A) = %s  -> unstable (positive eigenvalue)\n', mat2str(eig(A).', 4));
Wc = ctrb(A, B);
fprintf('    rank(Wc) = %d < 4  -> not controllable\n', rank(Wc));
fprintf('    controllable modes: eig(A11) = %s\n', mat2str(eig(A11).', 4));
fprintf('    uncontrollable modes: eig(A22) = %s  -> stable, so the system is stabilizable\n', mat2str(eig(A22).', 4));
[~, ~, ~, ~, kc] = ctrbf(A, B, C);
fprintf('    ctrbf: number of controllable states = %d\n', sum(kc));

%% (c) State feedback on the controllable part, poles {-2,-3}
fprintf('\n(c) K1 (Bass-Gura) = %s, K1 (acker) = %s\n', mat2str(bass_gura(A11, B1, p_des), 4), mat2str(K1, 4));
fprintf('    full gain K = %s\n', mat2str(K, 4));
fprintf('    eig(A - BK) = %s\n', mat2str(sort(eig(A - B*K)).', 4));

% open loop (K = 0), unit step
res_ol = run_case(mdl, zeros(1, 4), 1, zeros(4, 1), 1, 10);
% closed loop, zero input, non-zero initial state (all four modes excited)
x0_ic = [1; 0; 1; 1];
res_ic = run_case(mdl, K, 1, x0_ic, 0, 6);
% closed loop, unit step without precompensator
res_c = run_case(mdl, K, 1, zeros(4, 1), 1, 6);
fprintf('    step response without precompensator: y(end) = %.4f (expected 1/6)\n', res_c.y(end));

%% (d) Static precompensator
fprintf('\n(d) G_cl(0) = %.4f,  N = %.4f\n', 1/N, N);
res_d = run_case(mdl, K, N, zeros(4, 1), 1, 6);
info = stepinfo(res_d.y, res_d.t, 1);
fprintf('    y(end) = %.4f, rise time = %.3f s, settling time = %.3f s, overshoot = %.2f %%\n', ...
    res_d.y(end), info.RiseTime, info.SettlingTime, info.Overshoot);

%% Figures
fig = new_figure('Q3 open loop', 18, 7);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
nexttile(tl); plot(res_ol.t, res_ol.y); xlabel('Time (s)'); ylabel('$y(t)$'); title('Open-loop output (unit step)');
nexttile(tl); plot(res_ol.t, res_ol.x); xlabel('Time (s)'); title('Open-loop states');
legend('$x_1$', '$x_2$', '$x_3$', '$x_4$', 'Location', 'northwest');
save_fig(fig, 'q3_open_loop');

fig = new_figure('Q3 initial condition', 18, 7);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
nexttile(tl); plot(res_ic.t, res_ic.x(:, 1:2)); xlabel('Time (s)');
title('Controllable states (poles $-2,-3$)'); legend('$x_1$', '$x_2$');
nexttile(tl); plot(res_ic.t, res_ic.x(:, 3:4)); xlabel('Time (s)');
title('Uncontrollable states (modes $-5,-1$)'); legend('$x_3$', '$x_4$');
save_fig(fig, 'q3c_initial_condition');

fig = new_figure('Q3 step', 18, 7);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
nexttile(tl);
plot(res_c.t, res_c.y); hold on; plot(res_d.t, res_d.y); plot(res_d.t, ones(size(res_d.t)), 'k--', 'LineWidth', 1);
xlabel('Time (s)'); ylabel('$y(t)$'); title('Closed-loop output (unit step)');
legend('without $N$ (part c)', sprintf('with $N = %g$ (part d)', N), 'reference', 'Location', 'northeast');
nexttile(tl);
plot(res_d.t, res_d.x(:, 1:2)); xlabel('Time (s)'); title('States with precompensator');
legend('$x_1$', '$x_2$', 'Location', 'east');
save_fig(fig, 'q3cd_step');

%% ---------------------------------------------------------------- local functions
function res = run_case(mdl, K, N, x0, r_amp, T_end)
in = Simulink.SimulationInput(mdl);
in = in.setVariable('K', K, 'Workspace', mdl);
in = in.setVariable('N', N, 'Workspace', mdl);
in = in.setVariable('x0', x0, 'Workspace', mdl);
in = in.setVariable('r_amp', r_amp, 'Workspace', mdl);
in = in.setVariable('T_end', T_end, 'Workspace', mdl);
out = sim(in);
res = struct('t', out.tout, 'y', out.y, 'x', out.x);
end
