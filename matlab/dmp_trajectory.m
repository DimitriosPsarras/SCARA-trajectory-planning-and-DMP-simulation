function [r_dmp, rdot_dmp] = dmp_trajectory(y_goal, y_0d, ydot_0d,  dmp, t_all)

% Spatial scaling
y_goal = y_goal(:);
y0 = dmp.y0(:);
g_d = dmp.g_d(:);

den = g_d - y0;
%num = y_goal - y_0d;
num = y_goal - y_0d;     % g_new - y0_demo

scale = num ./ den;
scale(abs(den) < 1e-8) = 1;

% Initial conditions
% X = [y ; z]
n_coord = length(y0);
%z0 = zeros(n_coord,1);
z0 = dmp.t_d * ydot_0d;
X0 = [y_0d; z0];

% Ode45 solver
tspan = t_all;
t0 = t_all(1);

[~, X] = ode45(@(t,X)dmp_ode(t, X, dmp, y_goal, scale, t0), tspan, X0);

r_dmp = X(:, 1:n_coord);

z_dmp = X(:, n_coord+1:end);
rdot_dmp = z_dmp / dmp.t_d;

end


function dX = dmp_ode(t, X, dmp, y_goal, scale, t0)

n_coord = length(y_goal);

y = X(1:n_coord);
z = X(n_coord+1:end);

% analytical phase variable
t_local = t - t0;
x_phase = exp(-dmp.alpha_x * t_local / dmp.t_d);

% Gaussian basis functions
psi = exp(-dmp.h .* (x_phase - dmp.c).^2);
psi_sum = sum(psi);
f = ((psi * dmp.w) / psi_sum)' * x_phase;

Sg_f = scale .* f;

ydot = z / dmp.t_d;

zdot = (dmp.alpha_z * (dmp.beta_z * (y_goal - y) - z) + Sg_f) / dmp.t_d;

dX = [ydot; zdot];

end