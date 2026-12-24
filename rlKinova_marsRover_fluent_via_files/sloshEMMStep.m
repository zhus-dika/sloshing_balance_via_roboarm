function [s, acc, xeq] = sloshEMMStep(s, gApp, alphaV, P)
%SLOSHEMMSTEP  One call period (P(20)) of the slosh surrogate: one damped mode per horizontal axis.
%   s      - state [x; vx; y; vy]: shift of the water COM from rest in vessel axes, m and m/s
%   gApp   - apparent gravity g - a at the inner-bottom centre, vessel axes, m/s^2 (at rest [0; 0; -g])
%   alphaV - angular acceleration of the vessel, vessel axes, rad/s^2
%   P      - parameter vector from sloshParams
%   acc    - [ax; ay], COM acceleration relative to the vessel at the end of the step
%   xeq    - [x_eq; y_eq], quasi-static COM shift for these inputs
%   Model:
%     x'' = -2 zeta_x w_x x' - w_x^2 (|g_z|/g0) (x - x_eq) - mu_x H_x alpha_y,   x_eq = L^2/(12h) g_x/|g_z|
%     y'' = -2 zeta_y w_y y' - w_y^2 (|g_z|/g0) (y - y_eq) + mu_y H_y alpha_x,   y_eq = W^2/(12h) g_y/|g_z|
%   Inputs are held over the step; RK4 with two substeps. Usable in a MATLAB Function block.
nSub = 2;
dt = P(20)/nSub;
for i = 1:nSub
    k1 = rhs(s, gApp, alphaV, P);
    k2 = rhs(s + dt/2*k1, gApp, alphaV, P);
    k3 = rhs(s + dt/2*k2, gApp, alphaV, P);
    k4 = rhs(s + dt*k3, gApp, alphaV, P);
    s = s + dt/6*(k1 + 2*k2 + 2*k3 + k4);
end
[ds, xeq] = rhs(s, gApp, alphaV, P);
acc = [ds(2); ds(4)];
end

function [ds, xeq] = rhs(s, gApp, alphaV, P)
wx = 2*pi*P(1);
wy = 2*pi*P(2);
gz = max(abs(gApp(3)), 0.1*P(12));     % guard against near free fall
sc = gz/P(12);                          % frequency follows the effective gravity
xeq = [P(9)^2/(12*P(11))*gApp(1)/gz;  P(10)^2/(12*P(11))*gApp(2)/gz];
ax = -2*P(3)*wx*s(2) - wx^2*sc*(s(1) - xeq(1)) - P(7)*P(5)*alphaV(2);
ay = -2*P(4)*wy*s(4) - wy^2*sc*(s(3) - xeq(2)) + P(8)*P(6)*alphaV(1);
ds = [s(2); ax; s(4); ay];
end
