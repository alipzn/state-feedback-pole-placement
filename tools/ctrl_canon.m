function [Ac, Bc, Cc, Dc] = ctrl_canon(num, den)
% Controller canonical realization of num(s)/den(s) (proper, SISO).
den = den(find(den, 1):end);
n = numel(den) - 1;
num = [zeros(1, n + 1 - numel(num)) num] / den(1);
den = den / den(1);
Dc = num(1);
b = num(2:end) - Dc * den(2:end);
Ac = [zeros(n-1, 1) eye(n-1); -fliplr(den(2:end))];
Bc = [zeros(n-1, 1); 1];
Cc = fliplr(b);
end
