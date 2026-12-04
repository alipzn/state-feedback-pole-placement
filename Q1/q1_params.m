% Question 1 - plant (minimal controller-canonical realization) and controller gains.
% This file is also embedded in the model workspace of every Q1 Simulink model.

A = [0 1 0; 0 0 1; 6 -1 -4];
B = [0; 0; 1];
C = [10 1 0];
D = 0;
x0 = zeros(3, 1);

% (b)-(c) pole sets
p_fast = [-5+2j, -5-2j, -12];
p_slow = [-0.1, -1+0.5j, -1-0.5j];
K_fast = acker(A, B, p_fast);
K_slow = acker(A, B, p_slow);

% (d) state feedback + static precompensator, poles {-1,-2,-3}
p_d = [-1, -2, -3];
K_d = acker(A, B, p_d);
N_d = 1 / (-C / (A - B*K_d) * B);

% (e) integral state feedback, poles {-4,-2,-1+j,-1-j}
%     augmented state q' = r - y,  u = -K_e*x + Ki_e*q
p_e = [-4, -2, -1+1j, -1-1j];
Aa = [A zeros(3, 1); -C 0];
Ba = [B; 0];
Ka = acker(Aa, Ba, p_e);
K_e = Ka(1:3);
Ki_e = -Ka(4);

% simulation settings
r_amp = 1;  t_r = 0;      % unit step reference
d_amp = 1;  t_d = 15;     % input disturbance step (part f)
T_end = 30;
