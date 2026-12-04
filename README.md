# State Feedback & Pole Placement

Modern Control course project (MATLAB/Simulink): state-feedback design by pole placement, static precompensation, integral control and stabilizability.

**Authors:** Ali Pazani, Mohammadreza Amani

## Problems

1. **Pole placement and reference tracking** for

   $$G(s)=\frac{s^2+11s+10}{(s+3)(s^3+2s^2-s-2)}$$

   - Find a minimal realization and check controllability and observability.
   - Compute state-feedback gains with the Bass–Gura, Ackermann and controller-canonical methods for a fast pole set $`\lbrace -5\pm 2j,\ -12 \rbrace`$ and a slow one $`\lbrace -0.1,\ -1\pm 0.5j \rbrace`$, and compare the state responses.
   - Design a static precompensator (poles $`\lbrace -1,\ -2,\ -3 \rbrace`$) and an integral controller (poles $`\lbrace -4,\ -2,\ -1\pm j \rbrace`$) for zero steady-state error, and compare them under a disturbance.
2. **Zeros under state feedback**: show that for

   $`\displaystyle \dot x=\begin{bmatrix}0&1\\-1&-1\end{bmatrix}x+\begin{bmatrix}0\\1\end{bmatrix}u,\qquad y=\begin{bmatrix}1&1\end{bmatrix}x`$

   feedback $`u=-Kx+r`$ moves the poles but not the zero.
3. **Stabilizability**: show that controllability can be relaxed to stabilizability, then design state feedback (poles $`\lbrace -2,\ -3 \rbrace`$) and a precompensator for an unstable, uncontrollable 4th-order system.
4. **Cascaded block diagram**: find $`K_1, K_2, K_3`$ that place the closed-loop poles at $`\lbrace -4,\ -4\pm 4j \rbrace`$, and $`K_p`$ for zero steady-state error to a step.
