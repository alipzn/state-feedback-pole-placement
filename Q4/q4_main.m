%% Question 4 - Feedback gains of a cascaded block diagram
here = fileparts(mfilename('fullpath'));
addpath(here, fullfile(fileparts(here), 'tools'));
use_temp_cache;
if ~exist(fullfile(here, 'q4_block_diagram.slx'), 'file'), build_models(false); end
q4_params;
fprintf('\n==================== QUESTION 4 ====================\n');

fprintf('\nDesired polynomial: %s\n', mat2str(alpha));
fprintf('K1 = %.4f, K2 = %.4f, K3 = %.4f, Kp = %.4f\n', K1, K2, K3, Kp);

% state-space check: x3' = -4x3 + 2u, x2' = x3 - 2x2, x1' = x2 - 3x1, y = x1
A = [-3 1 0; 0 -2 1; 0 0 -4];
B = [0; 0; 2];
C = [1 0 0];
K = [K1 K2 K3];
T = ss(A - B*K, B*Kp, C, 0);
fprintf('closed-loop poles: %s\n', mat2str(pole(T).', 4));
fprintf('closed-loop DC gain: %.4f\n', dcgain(T));

out = sim('q4_block_diagram');
info = stepinfo(out.y, out.tout, 1);
fprintf('Simulink: y(end) = %.4f, rise time = %.3f s, settling time = %.3f s, overshoot = %.2f %%\n', ...
    out.y(end), info.RiseTime, info.SettlingTime, info.Overshoot);

fig = new_figure('Q4 step', 14, 8);
plot(out.tout, out.y); hold on; plot(out.tout, ones(size(out.tout)), 'k--', 'LineWidth', 1);
xlabel('Time (s)'); ylabel('$y(t)$'); legend('$y$', '$r$', 'Location', 'southeast');
title('Closed-loop step response');
save_fig(fig, 'q4_step');
