function K = bass_gura(A, B, p)
% Bass-Gura formula:  K = (alpha_bar - a_bar) * Psi^-1 * Wc^-1
n = size(A, 1);
a = poly(A);
alpha = real(poly(p));
Psi = toeplitz([1 zeros(1, n-1)], a(1:n));
K = (alpha(2:end) - a(2:end)) / Psi / ctrb(A, B);
end
