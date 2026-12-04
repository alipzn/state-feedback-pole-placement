% Question 3 - uncontrollable but stabilizable plant and its controller.
% This file is also embedded in the model workspace of the Q3 Simulink model.

A = [0 1 0 0; 2 -3 0 0; 0 0 -5 0; 0 0 -2 -1];
B = [0; 1; 0; 0];
C = [1 2 -8 1];
D = 0;

% controllable subsystem (x1, x2) and uncontrollable subsystem (x3, x4)
A11 = A(1:2, 1:2);  B1 = B(1:2);  C1 = C(1:2);
A22 = A(3:4, 3:4);

% (c) state feedback on the controllable part, poles {-2,-3}
p_des = [-2, -3];
K1 = acker(A11, B1, p_des);
K = [K1 0 0];

% (d) static precompensator for zero steady-state error
N = 1 / (-C / (A - B*K) * B);

% simulation settings (overridden from q3_main for each case)
x0 = zeros(4, 1);
r_amp = 1;  t_r = 0;
T_end = 10;
