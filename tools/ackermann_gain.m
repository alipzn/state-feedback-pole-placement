function K = ackermann_gain(A, B, p)
% Ackermann formula:  K = [0 ... 0 1] * Wc^-1 * alpha(A)
n = size(A, 1);
alpha = real(poly(p));
K = [zeros(1, n-1) 1] / ctrb(A, B) * polyvalm(alpha, A);
end
