function [q_all, qdot_all] = joint_space(r_all, rdot_all)

N = size(r_all,1);

q_all = zeros(N,4);
qdot_all = zeros(N,4);

% Inverse Kinematics
% Analytic solution
c2 = (r_all(:,1).^2 + r_all(:,2).^2 - 2) / 2;
s2 = sqrt(max(0, 1 - c2.^2)); % Calculate s2 ensuring non-negative input for sqrt

q_all(:,2) = atan2(s2, c2); % Compute the second joint angle, q2

k1 = 1 + c2;
k2 = s2;

q_all(:,1) = atan2(r_all(:,2), r_all(:,1)) - atan2(k2, k1) ; % Compute the first joint angle, q1

q_all(:,3) = 1.95 - r_all(:,3);

q_all(:,4) = q_all(:,1) + q_all(:,2) - r_all(:,4);

% Inverse Jacobian 
% Analytic Solution

l1 = 1;
l2 = 1;

xdot = rdot_all(:,1);
ydot = rdot_all(:,2);

for k = 1:N

    q1k = q_all(k,1);
    q2k = q_all(k,2);

    Jxy = [-l1*sin(q1k) - l2*sin(q1k + q2k),   -l2*sin(q1k + q2k);
        l1*cos(q1k) + l2*cos(q1k + q2k),    l2*cos(q1k + q2k)];

    vxy = [xdot(k); ydot(k)];

    if abs(det(Jxy)) < 1e-8
        warning('Near singularity at sample k = %d. Using pinv.', k);
        q12dot = pinv(Jxy) * vxy;
    else
        q12dot = Jxy \ vxy;
    end

    qdot_all(k,1) = q12dot(1);
    qdot_all(k,2) = q12dot(2);

end

qdot_all(:,3) = -rdot_all(:,3); 

qdot_all(:,4) = qdot_all(:,1) + qdot_all(:,2) -  rdot_all(:,4);

end