function [t_all, r_all, rdot_all, rddot_all] = effector_trajectory(t_nodes, dt, p, v, acc)

% create trajectory 
n = length(t_nodes) - 1;

t_all = [];
r_all = [];
rdot_all = [];
rddot_all = [];

for i=1:n
    t0 = t_nodes(i);
    tf = t_nodes(i+1);
    T  = tf - t0; % Duration of the segment

    r0 = p(i, :)';       % Initial position
    rf = p(i+1, :)';     % Final position

    v0 = v(i, :)';       % Initial velocity
    vf = v(i+1, :)';     % Final velocity

    acc0 = acc(i, :)';   % Initial acceleration
    accf = acc(i+1, :)'; % Final acceleration

    a = quintic_coefficients(T, r0, rf, v0, vf, acc0, accf);

    s = (0:dt:T)';
    t = t0 + s;

    r = a(1,:) + a(2,:) .* s + a(3,:) .* s.^2 + ...
        a(4,:) .* s.^3 + a(5,:) .* s.^4 + a(6,:) .* s.^5;

    rdot = a(2,:) + 2*a(3,:) .* s + 3*a(4,:) .* s.^2 + ...
        4*a(5,:) .* s.^3 + 5*a(6,:) .* s.^4;

    rddot = 2*a(3,:) + 6*a(4,:) .* s + ...
        12*a(5,:) .* s.^2 + 20*a(6,:) .* s.^3;

    if(i>1)
        t = t(2:end);
        r = r(2:end,:);
        rdot = rdot(2:end,:);
        rddot = rddot(2:end,:);
    end

    t_all = [t_all; t(:)]; 
    r_all = [r_all; r]; 
    rdot_all = [rdot_all; rdot]; 
    rddot_all = [rddot_all; rddot]; 
end

end

function a = quintic_coefficients(T, r0, rf, v0, vf, acc0, accf)

M = [1 0    0       0        0         0;
     0 1    0       0        0         0;
     0 0    2       0        0         0;
     1 T    T^2     T^3      T^4       T^5;
     0 1    2*T     3*T^2    4*T^3     5*T^4;
     0 0    2       6*T      12*T^2    20*T^3];

b = [r0.';
     v0.';
     acc0.';
     rf.';
     vf.';
     accf.'];

a = M \ b;

end