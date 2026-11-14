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

[t_all, r_all, rdot_all, rddot_all] = effector_trajectory(t_nodes, dt, p, v, acc);
[q_all, qdot_all] = joint_space(r_all, rdot_all);

%% PART 2 - DMP position adaptation, ignore phi

% Demo trajectory from part 1
r_demo = r_all(:,1:3); 
rdot_demo = rdot_all(:,1:3); 
rddot_demo = rddot_all(:,1:3);

% Index for each segment
idx1 = find(abs(t_all - t_nodes(6)) < 1e-9, 1);    % P4.5
idx2 = find(abs(t_all - t_nodes(11)) < 1e-9, 1);   % P9
idx3 = find(abs(t_all - t_nodes(end)) < 1e-9, 1);   % P10

% Segment P4 -> P9
t_seg_4to9 = t_all(idx1:idx2);
r_seg_4to9 = r_demo(idx1:idx2,:);
rdot_seg_4to9 = rdot_demo(idx1:idx2,:);
rddot_seg_4to9 = rddot_demo(idx1:idx2,:);

% Segment P9 -> P10
t_seg_9to10 = t_all(idx2:idx3);
r_seg_9to10 = r_demo(idx2:idx3,:);
rdot_seg_9to10 = rdot_demo(idx2:idx3,:);
rddot_seg_9to10 = rddot_demo(idx2:idx3,:);

% Train DMPs
dmp_4to9  = dmp_training(t_seg_4to9, r_seg_4to9, rdot_seg_4to9, rddot_seg_4to9, 30);
dmp_9to10 = dmp_training(t_seg_9to10, r_seg_9to10, rdot_seg_9to10, rddot_seg_9to10, 30);

% Store generated DMP trajectories for the required comparisons
dmp_sim_4to9 = cell(3,1);
dmp_sim_9to10 = cell(3,1);

% Three assembly cycles
deltas = [ 0     0      0;
          -0.2   0.2    0;
           0.4  -0.15   0];

t_part2 = [];
r_part2 = [];
rdot_part2 = [];

t_nodes_part2 = [];
p_nodes_part2 = [];

for cycle = 1:3

    delta = deltas(cycle,:)';

    if cycle == 1
        % delta_1: use results from part 1
        r_cycle = r_all;
        rdot_cycle = rdot_all;

    else
        % P0 -> P4 unchanged from part 1
        r_start = r_all(1:idx1,:);
        rdot_start = rdot_all(1:idx1,:);

        % P4 -> P9
        y0_4to9 = dmp_4to9.y0(:);
        %y0_dot_4to9 = dmp_4to9.y0_dot(:);
        y0_dot_4to9 = rdot_all(idx1,1:3)';
        y_goal_4to9 = dmp_4to9.g_d(:) + delta;

        [r_dmp_4to9, rdot_dmp_4to9] = dmp_trajectory(y_goal_4to9, y0_4to9, y0_dot_4to9, ...
            dmp_4to9, t_seg_4to9);

        dmp_sim_4to9{cycle} = r_dmp_4to9;

        phi_4to9 = r_all(idx1:idx2,4);
        phidot_4to9 = rdot_all(idx1:idx2,4);

        r_4to9    = [r_dmp_4to9, phi_4to9];
        rdot_4to9 = [rdot_dmp_4to9, phidot_4to9];

        % P9 -> P10 = initial position
        y0_9to10 = r_dmp_4to9(end,:)';
        y0_dot_9to10 = rdot_dmp_4to9(end,:)';

        y_goal_9to10 = dmp_9to10.g_d(:);

        [r_dmp_9to10, rdot_dmp_9to10] = dmp_trajectory(y_goal_9to10, y0_9to10, y0_dot_9to10, ...
            dmp_9to10, t_seg_9to10);

        dmp_sim_9to10{cycle} = r_dmp_9to10;

        phi_9to10 = r_all(idx2:idx3,4);
        phidot_9to10 = rdot_all(idx2:idx3,4);

        r_9to10 = [r_dmp_9to10, phi_9to10];
        rdot_9to10 = [rdot_dmp_9to10, phidot_9to10];

        % Join one full cycle without duplicate samples
        r_cycle = [r_start;
                   r_4to9(2:end,:);
                   r_9to10(2:end,:)];

        rdot_cycle = [rdot_start;
                      rdot_4to9(2:end,:);
                      rdot_9to10(2:end,:)];
    end

    % Time of this cycle
    t_cycle = t_all + (cycle-1)*t_all(end);

    % Avoid duplicate sample between cycles
    if cycle > 1
        t_cycle = t_cycle(2:end);
        r_cycle = r_cycle(2:end,:);
        rdot_cycle = rdot_cycle(2:end,:);
    end

    t_part2 = [t_part2; t_cycle(:)];
    r_part2 = [r_part2; r_cycle];
    rdot_part2 = [rdot_part2; rdot_cycle];

   % Nodes for plotting
    p_cycle = p;

    if cycle > 1
    % Με τη νέα πόζα:
    % row 7 = P5, row 8 = P6, row 9 = P7, row 10 = P8, row 11 = P9
    % Αυτά είναι σχετικά με το μετατοπισμένο TB.
    % Το P4.5 και το P10 μένουν αμετακίνητα.
        p_cycle(7:11,1:3) = p_cycle(7:11,1:3) + delta';
    end

    t_nodes_cycle = t_nodes + (cycle-1)*t_all(end);

    if cycle > 1
        t_nodes_cycle = t_nodes_cycle(2:end);
        p_cycle = p_cycle(2:end,:);
    end

    t_nodes_part2 = [t_nodes_part2, t_nodes_cycle];
    p_nodes_part2 = [p_nodes_part2; p_cycle];

end

%% Joint space for the three cycles
[q_part2, qdot_part2] = joint_space(r_part2, rdot_part2);

figure; plot(t_part2, rad2deg(q_part2(:,2)));
ylabel('q2 [deg]'); grid on;
yline(180, 'r--'); yline(-180, 'r--');
title('q2 - check singularity margin');

%% PART 2 PLOTS - Question 2

set(groot, ...
    'defaultFigureColor', 'w', ...
    'defaultAxesColor', 'w', ...
    'defaultAxesXColor', 'k', ...
    'defaultAxesYColor', 'k', ...
    'defaultAxesZColor', 'k', ...
    'defaultTextColor', 'k', ...
    'defaultLegendColor', 'w', ...
    'defaultLegendTextColor', 'k', ...
    'defaultAxesFontName', 'Helvetica', ...
    'defaultTextFontName', 'Helvetica', ...
    'defaultAxesFontSize', 9, ...
    'defaultAxesTitleFontWeight', 'bold', ...
    'defaultAxesTitleFontSizeMultiplier', 1.0, ...
    'defaultLineLineWidth', 1.2, ...
    'defaultAxesBox', 'on', ...
    'defaultAxesGridColor', [0.55 0.55 0.55], ...
    'defaultAxesGridAlpha', 0.65, ...
    'defaultAxesGridLineStyle', '-' ...
    );

node_style = {'o', 'MarkerSize', 4.5, ...
              'MarkerEdgeColor', 'k', ...
              'MarkerFaceColor', [0.85 0.33 0.10]};

labels_r = {'x\ [m]', 'y\ [m]', 'z\ [m]', '\phi\ [rad]'};
labels_v = {'\dot{x}\ [m/s]', '\dot{y}\ [m/s]', ...
            '\dot{z}\ [m/s]', '\dot{\phi}\ [rad/s]'};
labels_q = {'q_1\ [rad]', 'q_2\ [rad]', 'q_3\ [m]', 'q_4\ [rad]'};
labels_qd = {'\dot{q}_1\ [rad/s]', '\dot{q}_2\ [rad/s]', ...
             '\dot{q}_3\ [m/s]', '\dot{q}_4\ [rad/s]'};

%% End-effector position
figPos = figure('Name', 'Part 2 - End-Effector Position', ...
    'Color', 'w', 'Renderer', 'painters', ...
    'Units', 'centimeters', 'Position', [2 2 15 13]);

for j = 1:4
    subplot(4,1,j);
    plot(t_part2, r_part2(:,j), 'b');
    hold on;
    plot(t_nodes_part2, p_nodes_part2(:,j), node_style{:});
    grid on;
    xlim([t_part2(1), t_part2(end)]);
    ylabel(['$' labels_r{j} '$'], 'Interpreter', 'latex');

    if j == 1
        legend({'Trajectory', 'Waypoints'}, ...
            'Location', 'best', 'FontName', 'Helvetica', 'FontSize', 8);
    end
end

xlabel('$t\ \mathrm{[s]}$', 'Interpreter', 'latex');
sgtitle('End-Effector Position', ...
    'FontName', 'Helvetica', 'FontWeight', 'bold', ...
    'FontSize', 12, 'Color', 'k', 'Interpreter', 'none');

%% End-effector velocity
figVel = figure('Name', 'Part 2 - End-Effector Velocity', ...
    'Color', 'w', 'Renderer', 'painters', ...
    'Units', 'centimeters', 'Position', [2 2 15 13]);

for j = 1:4
    subplot(4,1,j);
    plot(t_part2, rdot_part2(:,j), 'b');
    grid on;
    xlim([t_part2(1), t_part2(end)]);
    ylabel(['$' labels_v{j} '$'], 'Interpreter', 'latex');

    if j == 1
        legend({'Trajectory'}, ...
            'Location', 'best', 'FontName', 'Helvetica', 'FontSize', 8);
    end
end

xlabel('$t\ \mathrm{[s]}$', 'Interpreter', 'latex');
sgtitle('End-Effector Velocity', ...
    'FontName', 'Helvetica', 'FontWeight', 'bold', ...
    'FontSize', 12, 'Color', 'k', 'Interpreter', 'none');

%% Joint positions
figJointPos = figure('Name', 'Part 2 - Joint Positions', ...
    'Color', 'w', 'Renderer', 'painters', ...
    'Units', 'centimeters', 'Position', [2 2 15 13]);

for j = 1:4
    subplot(4,1,j);
    plot(t_part2, q_part2(:,j), 'b');
    grid on;
    xlim([t_part2(1), t_part2(end)]);
    ylabel(['$' labels_q{j} '$'], 'Interpreter', 'latex');

    if j == 1
        legend({'Joint trajectory'}, ...
            'Location', 'best', 'FontName', 'Helvetica', 'FontSize', 8);
    end
end

xlabel('$t\ \mathrm{[s]}$', 'Interpreter', 'latex');
sgtitle('Joint Positions', ...
    'FontName', 'Helvetica', 'FontWeight', 'bold', ...
    'FontSize', 12, 'Color', 'k', 'Interpreter', 'none');

%% Joint velocities
figJointVel = figure('Name', 'Part 2 - Joint Velocities', ...
    'Color', 'w', 'Renderer', 'painters', ...
    'Units', 'centimeters', 'Position', [2 2 15 13]);

for j = 1:4
    subplot(4,1,j);
    plot(t_part2, qdot_part2(:,j), 'b');
    grid on;
    xlim([t_part2(1), t_part2(end)]);
    ylabel(['$' labels_qd{j} '$'], 'Interpreter', 'latex');

    if j == 1
        legend({'Joint velocity'}, ...
            'Location', 'best', 'FontName', 'Helvetica', 'FontSize', 8);
    end
end

xlabel('$t\ \mathrm{[s]}$', 'Interpreter', 'latex');
sgtitle('Joint Velocities', ...
    'FontName', 'Helvetica', 'FontWeight', 'bold', ...
    'FontSize', 12, 'Color', 'k', 'Interpreter', 'none');

%% Required DMP comparison: P4.5 to P9
% Χρησιμοποιούμε τον απόλυτο χρόνο του segment (από 4.5s έως 10.5s)
figDmp1 = figure('Name', 'DMP Comparison - P4.5 to P9', ...
    'Color', 'w', 'Renderer', 'painters', ...
    'Units', 'centimeters', 'Position', [2 2 15 11]);
for j = 1:3
    subplot(3,1,j);
    plot(t_seg_4to9, r_seg_4to9(:,j), 'k--'); % Εκπαίδευση στον σωστό χρόνο
    hold on;
    plot(t_seg_4to9, dmp_sim_4to9{2}(:,j), 'b'); % Simulation 2 (ευθυγραμμισμένο χρονικά)
    plot(t_seg_4to9, dmp_sim_4to9{3}(:,j), 'r'); % Simulation 3 (ευθυγραμμισμένο χρονικά)
    grid on;
    xlim([t_seg_4to9(1), t_seg_4to9(end)]); % Ο άξονας x θα δείχνει πλέον [4.5, 10.5]
    ylabel(['$' labels_r{j} '$'], 'Interpreter', 'latex');
    if j == 1
        legend({'Training trajectory', 'Simulation 2', 'Simulation 3'}, ...
            'Location', 'best', 'FontName', 'Helvetica', 'FontSize', 8);
    end
end
xlabel('$t\ \mathrm{[s]}$', 'Interpreter', 'latex');
sgtitle('DMP Comparison: P4.5 to P9', ...
    'FontName', 'Helvetica', 'FontWeight', 'bold', ...
    'FontSize', 12, 'Color', 'k', 'Interpreter', 'none');

%% Required DMP comparison: P9 to P10
% Χρησιμοποιούμε τον απόλυτο χρόνο του segment (από 10.5s έως 12s)
figDmp2 = figure('Name', 'DMP Comparison - P9 to P10', ...
    'Color', 'w', 'Renderer', 'painters', ...
    'Units', 'centimeters', 'Position', [2 2 15 11]);
for j = 1:3
    subplot(3,1,j);
    plot(t_seg_9to10, r_seg_9to10(:,j), 'k--'); % Εκπαίδευση στον σωστό χρόνο
    hold on;
    plot(t_seg_9to10, dmp_sim_9to10{2}(:,j), 'b');
    plot(t_seg_9to10, dmp_sim_9to10{3}(:,j), 'r');
    grid on;
    xlim([t_seg_9to10(1), t_seg_9to10(end)]); % Ο άξονας x θα δείχνει πλέον [10.5, 12]
    ylabel(['$' labels_r{j} '$'], 'Interpreter', 'latex');
    if j == 1
        legend({'Training trajectory', 'Simulation 2', 'Simulation 3'}, ...
            'Location', 'best', 'FontName', 'Helvetica', 'FontSize', 8);
    end
end
xlabel('$t\ \mathrm{[s]}$', 'Interpreter', 'latex');
sgtitle('DMP Comparison: P9 to P10', ...
    'FontName', 'Helvetica', 'FontWeight', 'bold', ...
    'FontSize', 12, 'Color', 'k', 'Interpreter', 'none');

%% PART 2 ANIMATION

skip = 100;

figure('Name','SCARA animation - three DMP cycles');
scara.plot(q_part2(1:skip:end,:), ...
    'workspace', [-2.5 2.5 -2.5 2.5 0 3]);