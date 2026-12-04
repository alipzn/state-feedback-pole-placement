%% Question 2 - State feedback does not move the zeros of a SISO system
% Analytic results (derived in the report):
%   (a) G(s)    = C (sI - A)^-1 B = (s + 1) / (s^2 + s + 1)
%   (b) u = -[k1 k2] x + r  ->  dx/dt = [0 1; -1-k1 -1-k2] x + [0; 1] r,  y = [1 1] x
%   (c) G_cl(s) = (s + 1) / (s^2 + (1 + k2) s + (1 + k1))   -> zero stays at s = -1
here = fileparts(mfilename('fullpath'));
addpath(here, fullfile(fileparts(here), 'tools'));
fprintf('\n==================== QUESTION 2 ====================\n');

A = [0 1; -1 -1];
B = [0; 1];
C = [1 1];

%% (a) Open-loop transfer function
[num_ol, den_ol] = ss2tf(A, B, C, 0);
fprintf('\n(a) G(s): num = %s, den = %s\n', mat2str(num_ol, 4), mat2str(den_ol, 4));

%% (b)-(c) Closed loop for several gains: numerator never changes
gains = [0 0; 3 2; 11 6; -0.5 4; 20 1];
rows = zeros(size(gains, 1), 6);
for i = 1:size(gains, 1)
    K = gains(i, :);
    [num_cl, den_cl] = ss2tf(A - B*K, B, C, 0);
    expected_den = [1, 1 + K(2), 1 + K(1)];
    rows(i, :) = [K, num_cl(2:3), real(roots(num_cl(2:3))), norm(den_cl - expected_den)];
end
fprintf('(b)-(c) closed-loop numerator for different gains:\n');
disp(array2table(round(rows, 6), 'VariableNames', ...
    {'k1', 'k2', 'num_s', 'num_1', 'zero', 'den_error'}, 'RowNames', cellstr(compose('case %d', 1:size(gains, 1)))));

%% Pole-zero map
gains_plot = gains(1:3, :);
fig = new_figure('Q2 pole-zero map', 14, 9);
colors = lines(size(gains_plot, 1));
hold on;
for i = 1:size(gains_plot, 1)
    sys_i = ss(A - B*gains_plot(i, :), B, C, 0);
    p = pole(sys_i);  z = tzero(sys_i);
    plot(real(p), imag(p), 'x', 'Color', colors(i, :), 'MarkerSize', 10, 'LineWidth', 2, ...
        'DisplayName', sprintf('poles, $K = [%g\\;%g]$', gains_plot(i, :)));
    plot(real(z), imag(z), 'o', 'Color', colors(i, :), 'MarkerSize', 8 + 4*i, 'LineWidth', 1.5, ...
        'HandleVisibility', 'off');
end
xline(0, 'k:', 'HandleVisibility', 'off'); yline(0, 'k:', 'HandleVisibility', 'off');
xlabel('Real axis'); ylabel('Imaginary axis'); title('The zero ($\circ$) stays at $s=-1$ for every $K$');
legend('Location', 'northwest');
save_fig(fig, 'q2_pzmap');
