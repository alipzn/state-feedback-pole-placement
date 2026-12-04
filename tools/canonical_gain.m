function K = canonical_gain(A, B, p)
% Gain via the controller canonical form:  K = Kc * Tc^-1,  x = Tc*z
n = size(A, 1);
a = poly(A);
alpha = real(poly(p));
[Ac, Bc] = ctrl_canon(1, a);
Tc = ctrb(A, B) / ctrb(Ac, Bc);
Kc = fliplr(alpha(2:end) - a(2:end));
K = Kc / Tc;
end
