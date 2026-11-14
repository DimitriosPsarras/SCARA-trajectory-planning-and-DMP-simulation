clc; close all; clear;

[scara, qRobot0] = create_robot();
T0 = scara.fkine(qRobot0');

dt = 1e-3;

t_nodes = [0 1.5 2   2.5  3   4.5   6  8  9   9.5 10.5 12];
 %POZES      %1  %2  %3   %4  %4.5  %5 %6 %7  %8   %9  %10

p = [0.7071 -0.2929 1.85    0.7854; % initial position 
    -0.05   -1      1.85    0;      % above Ta - P(1)
     0.1    -1      1.68    0;      % close to Ta - P(2)
     0.25   -1      1.68    0;      % close on Ta - P(3)
     0.4    -1      1.85    0;      % avoid collision with roadA - P(4)
     0.6     0      1.85    0;      % q2 - P(4.5)
     0.08    1      1.85    0;      % go above Tb - P(5)
     0.08    1      1.25    0;      % close to Tb - P(6)
     0.08    1      1.25    -pi/2;  % screw Ta - Tb - P(7)
     0.08    1      1.25    -pi/2;  % Effector open in 0.5s - P(8)
     0.08    1      1.75    -pi/2;  % get distance form object - P(9)
     0.7071 -0.2929 1.85    0.7854 ];  % go to initial position - P(10)

v = [0  0   0   0;    % init
    0.3 0   0   0;    % P(1)
    0.3 0   0   0;    % P(2)
    0.3 0   0   0;    % P(3) 
    0.3 0   0   0;    % P(4)
    0.3 0   0   0;    % P(4.5)
     0  0   0   0;
     0  0   0   0;
     0  0   0   0;
     0  0   0   0
     0  0   0   0;
     0  0   0   0];

acc = zeros(size(p));

[t_all, r_all, rdot_all, ~] = effector_trajectory(t_nodes, dt, p, v, acc);

x = r_all(:,1);
y = r_all(:,2);
z = r_all(:,3);
phi = r_all(:,4);

xdot = rdot_all(:,1);
ydot = rdot_all(:,2);
zdot = rdot_all(:,3);
phidot = rdot_all(:,4);

% Joint space analysis

[q_all, qdot_all] = joint_space(r_all, rdot_all);

%% PLOTS PART 1 - Small separate report figures
set(groot, ...
    'defaultFigureColor', 'w', ...
    'defaultAxesFontName', 'Arial', ...
    'defaultTextFontName', 'Arial', ...
    'defaultAxesFontSize', 9, ...
    'defaultAxesTitleFontWeight', 'normal', ...
    'defaultAxesTitleFontSizeMultiplier', 1.0, ...
    'defaultLineLineWidth', 1.2, ...
    'defaultAxesBox', 'on', ...
    'defaultAxesGridAlpha', 0.18);

node_style = {'o', 'MarkerSize', 4.5, ...
              'MarkerEdgeColor', 'k', ...
              'MarkerFaceColor', [0.85 0.33 0.10]};

labels_r = {'x\ [m]', 'y\ [m]', 'z\ [m]', '\phi\ [rad]'};
labels_v = {'\dot{x}\ [m/s]', '\dot{y}\ [m/s]', ...
            '\dot{z}\ [m/s]', '\dot{\phi}\ [rad/s]'};
labels_q = {'q_1\ [rad]', 'q_2\ [rad]', 'q_3\ [m]', 'q_4\ [rad]'};
labels_qd = {'\dot{q}_1\ [rad/s]', '\dot{q}_2\ [rad/s]', ...
             '\dot{q}_3\ [m/s]', '\dot{q}_4\ [rad/s]'};

%% 1. End-effector position
figPos = figure('Name', 'End-Effector Position', ...
    'Color', 'w', 'Renderer', 'painters', ...
    'Units', 'centimeters', 'Position', [2 2 15 13]);

for j = 1:4
    subplot(4,1,j);
    plot(t_all, r_all(:,j), 'b');
    hold on;
    plot(t_nodes, p(:,j), node_style{:});
    grid on;
    xlim([t_all(1), t_all(end)]);
    ylabel(['$' labels_r{j} '$'], 'Interpreter', 'latex');

    if j == 1
        legend({'Trajectory', 'Waypoints'}, ...
            'Location', 'best', 'FontName', 'Arial', 'FontSize', 8);
    end
end
xlabel('$t\ \mathrm{[s]}$', 'Interpreter', 'latex');
sgtitle('End-Effector Position', ...
    'FontName', 'Helvetica', ...
    'FontWeight', 'bold', ...
    'FontSize', 12, ...
    'Color', 'k', ...
    'Interpreter', 'none');

%% 2. End-effector velocity
figVel = figure('Name', 'End-Effector Velocity', ...
    'Color', 'w', 'Renderer', 'painters', ...
    'Units', 'centimeters', 'Position', [2 2 15 13]);

for j = 1:4
    subplot(4,1,j);
    plot(t_all, rdot_all(:,j), 'b');
    hold on;
    plot(t_nodes, v(:,j), node_style{:});
    grid on;
    xlim([t_all(1), t_all(end)]);
    ylabel(['$' labels_v{j} '$'], 'Interpreter', 'latex');

    if j == 1
        legend({'Trajectory', 'Waypoint velocity'}, ...
            'Location', 'best', 'FontName', 'Arial', 'FontSize', 8);
    end
end
xlabel('$t\ \mathrm{[s]}$', 'Interpreter', 'latex');
sgtitle('End-Effector Velocity', ...
    'FontName', 'Helvetica', ...
    'FontWeight', 'bold', ...
    'FontSize', 12, ...
    'Color', 'k', ...
    'Interpreter', 'none');

%% 3. Joint positions
figJointPos = figure('Name', 'Joint Positions', ...
    'Color', 'w', 'Renderer', 'painters', ...
    'Units', 'centimeters', 'Position', [2 2 15 13]);

for j = 1:4
    subplot(4,1,j);
    plot(t_all, q_all(:,j), 'b');
    grid on;
    xlim([t_all(1), t_all(end)]);
    ylabel(['$' labels_q{j} '$'], 'Interpreter', 'latex');

    if j == 1
        legend({'Joint trajectory'}, ...
            'Location', 'best', 'FontName', 'Arial', 'FontSize', 8);
    end
end
xlabel('$t\ \mathrm{[s]}$', 'Interpreter', 'latex');
sgtitle('Joint-space positions', ...
    'FontName', 'Helvetica', ...
    'FontWeight', 'bold', ...
    'FontSize', 12, ...
    'Color', 'k', ...
    'Interpreter', 'none');

%% 4. Joint velocities
figJointVel = figure('Name', 'Joint Velocities', ...
    'Color', 'w', 'Renderer', 'painters', ...
    'Units', 'centimeters', 'Position', [2 2 15 13]);

for j = 1:4
    subplot(4,1,j);
    plot(t_all, qdot_all(:,j), 'b');
    grid on;
    xlim([t_all(1), t_all(end)]);
    ylabel(['$' labels_qd{j} '$'], 'Interpreter', 'latex');

    if j == 1
        legend({'Joint velocity'}, ...
            'Location', 'best', 'FontName', 'Arial', 'FontSize', 8);
    end
end
xlabel('$t\ \mathrm{[s]}$', 'Interpreter', 'latex');
sgtitle('Joint-space velocities', ...
    'FontName', 'Helvetica', ...
    'FontWeight', 'bold', ...
    'FontSize', 12, ...
    'Color', 'k', ...
    'Interpreter', 'none');

%% 5. 3D end-effector path
figPath = figure('Name', '3D End-Effector Path', ...
    'Color', 'w', 'Renderer', 'painters', ...
    'Units', 'centimeters', 'Position', [34 2 13 11]);

plot3(r_all(:,1), r_all(:,2), r_all(:,3), 'b');
hold on;
plot3(p(:,1), p(:,2), p(:,3), node_style{:});
grid on;
axis equal;
view(45, 30);

text(p(:,1)+0.02, p(:,2)+0.02, p(:,3)+0.02, ...
    compose('P_{%d}', 0:size(p,1)-1), ...
    'Interpreter', 'tex', 'FontSize', 8);

xlabel('$x\ \mathrm{[m]}$', 'Interpreter', 'latex');
ylabel('$y\ \mathrm{[m]}$', 'Interpreter', 'latex');
zlabel('$z\ \mathrm{[m]}$', 'Interpreter', 'latex');
title('End-Effector Path-Trajectory in Cartesian Space', ...
    'FontName', 'Helvetica', ...
    'FontWeight', 'bold', ...
    'FontSize', 11, ...
    'Color', 'k', ...
    'Interpreter', 'none');
legend({'Trajectory', 'Waypoints'}, ...
    'Location', 'best', 'FontName', 'Arial', 'FontSize', 8);

%% ANIMATION

skip = 100;

figure('Name','SCARA animation - baseline cycle');
scara.plot(q_all(1:skip:end,:), ...
    'workspace', [-2.5 2.5 -2.5 2.5 0 3]);


