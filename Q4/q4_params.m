% Question 4 - feedback gains of the cascaded block diagram.
% This file is also embedded in the model workspace of the Q4 Simulink model.
%
% Closed-loop characteristic polynomial:
%   s^3 + (9 + 2K3) s^2 + (26 + 2K2 + 10K3) s + (24 + 2K1 + 6K2 + 12K3)

p_des = [-4, -4+4j, -4-4j];
alpha = real(poly(p_des));                 % s^3 + 12 s^2 + 64 s + 128

M = [0 0 2; 0 2 10; 2 6 12];               % coefficient increments vs [K1; K2; K3]
gains = M \ (alpha(2:4).' - [9; 26; 24]);
K1 = gains(1);  K2 = gains(2);  K3 = gains(3);

Kp = alpha(4) / 2;                          % Y/R = 2Kp / Delta(s),  Delta(0) = 128

r_amp = 1;  t_r = 0;
T_end = 3;
