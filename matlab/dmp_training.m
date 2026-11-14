function dmp = dmp_training(t_all, y_d, ydot_d, yddot_d, N)

% this function trains DMP algorithm 
% uses demo segments of trajectory from part 1

% dmp params
t_d = t_all(end) - t_all(1);
alpha_x = 5;
alpha_z = 40;
beta_z = 10;

g_d = y_d(end,:); % goal position

% autonomous system
time_norm = (t_all - t_all(1)) / t_d;
x_t = exp(-alpha_x * time_norm);

% place centers uniformly in time
t_centers = linspace(0, t_d, N);
c = exp(-alpha_x * t_centers / t_d);

% set widths
h = zeros(1, N);
for i = 1:N-1
    h(i) = 1 / (c(i+1) - c(i))^2;
end
h(N) = h(N-1);

psi = zeros(length(x_t), N);
for i = 1:N
    psi(:, i) = exp(-h(i) * (x_t - c(i)).^2);
end

% unknown weights
% N weights each gaussian of each coordinate
w = zeros(N, size(y_d, 2));

for coordinate = 1:size(y_d,2)

    f_d = t_d^2 * yddot_d(:,coordinate) - alpha_z*(beta_z*(g_d(coordinate) - y_d(:,coordinate)) ...
        - t_d * ydot_d(:,coordinate));

    % Calculate the weights for the DMP
    for i = 1:N
        sum1 = sum(psi(:,i) .* x_t .* f_d);
        sum2 = sum(psi(:,i) .* x_t.^2);

        if abs(sum2) < 1e-12
            w(i, coordinate) = 0;
        else
            w(i, coordinate) = sum1 / sum2;
        end
    end
end

dmp.t_d = t_d;
dmp.N = N;
dmp.alpha_x = alpha_x;
dmp.alpha_z = alpha_z;
dmp.beta_z = beta_z;
dmp.y0 = y_d(1, :)';
dmp.y0_dot = ydot_d(1,:)';
dmp.yf_dot = ydot_d(end,:)';
dmp.g_d = g_d;
dmp.c = c;
dmp.h = h;
dmp.w = w;

end