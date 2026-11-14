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

[t_all, r_all, rdot_all, rddot_all] = ...
    effector_trajectory(t_nodes, dt, p, v, acc);

%% DMP training: P4.5 -> P5, P5 -> P9, P9 -> P10
idx1 = find(abs(t_all - t_nodes(6))  < 1e-9, 1);  % P(4.5)
idx2 = find(abs(t_all - t_nodes(7))  < 1e-9, 1);  % P5
idx3 = find(abs(t_all - t_nodes(11)) < 1e-9, 1);  % P9
idx4 = find(abs(t_all - t_nodes(end)) < 1e-9, 1);  % P10

t_seg_4to5 = t_all(idx1:idx2);
t_seg_5to9 = t_all(idx2:idx3);
t_seg_9to10 = t_all(idx3:idx4);

dmp_train_4to5 = dmp_training(t_seg_4to5, ...
    r_all(idx1:idx2,:), rdot_all(idx1:idx2,:), ...
    rddot_all(idx1:idx2,:), 30);

dmp_train_5to9 = dmp_training(t_seg_5to9, ...
    r_all(idx2:idx3,:), rdot_all(idx2:idx3,:), ...
    rddot_all(idx2:idx3,:), 30);

dmp_train_9to10 = dmp_training(t_seg_9to10, ...
    r_all(idx3:idx4,:), rdot_all(idx3:idx4,:), ...
    rddot_all(idx3:idx4,:), 30);

%% Three assembly cycles
% The fourth element is delta_phi around -z_W.
deltas = [ 0.0   0.00  0.0   0;
          -0.2   0.20  0.0  -pi/9;
           0.4  -0.15  0.0   5*pi/36];

t_part2 = [];
r_part2 = [];
rdot_part2 = [];
t_nodes_part2 = [];
p_nodes_part2 = [];

% Stored only for the DMP comparison plots of cycles 2 and 3.
dmp_run_4to5 = cell(3,1);
dmp_run_5to9 = cell(3,1);
dmp_run_9to10 = cell(3,1);

for cycle = 1:3
    delta = deltas(cycle,:)';

    if cycle == 1
        % delta_1 = 0: use the Part 1 trajectory.
        r_cycle = r_all;
        rdot_cycle = rdot_all;

    else
        % P0 -> P4 is unaffected by the pose of part B.
        r_start = r_all(1:idx1,:);
        rdot_start = rdot_all(1:idx1,:);

        % DMP 1: P4 -> P5. It aligns the end effector while moving above B.
        y0_4to5 = dmp_train_4to5.y0(:);
        y0_dot_4to5 = rdot_start(idx1,:)';

        g_4to5 = dmp_train_4to5.g_d(:) + delta;
        [r_4to5, rdot_4to5] = dmp_trajectory( ...
            g_4to5, y0_4to5, y0_dot_4to5, dmp_train_4to5, t_seg_4to5);

        % DMP 2: P5 -> P9. Both start and goal have the same pose offset.
        % Therefore the P6 -> P7 screwing rotation remains exactly -pi/2.
        y0_5to9 = r_4to5(end,:)';
        y0_dot_5to9 = rdot_4to5(end,:)';

        g_5to9 = dmp_train_5to9.g_d(:) + delta;
        [r_5to9, rdot_5to9] = dmp_trajectory( ...
            g_5to9, y0_5to9, y0_dot_5to9, dmp_train_5to9, t_seg_5to9);

        % DMP 3: P9 -> P10. Return to the unchanged initial end pose.
        y0_9to10 = r_5to9(end,:)';
        y0_dot_9to10 = rdot_5to9(end,:)';

        g_9to10 = dmp_train_9to10.g_d(:);
        [r_9to10, rdot_9to10] = dmp_trajectory( ...
            g_9to10, y0_9to10, y0_dot_9to10, dmp_train_9to10, t_seg_9to10);


        % Remove duplicate samples at P4, P5 and P9.
        r_cycle = [r_start;
                   r_4to5(2:end,:);
                   r_5to9(2:end,:);
                   r_9to10(2:end,:)];
        rdot_cycle = [rdot_start;
                      rdot_4to5(2:end,:);
                      rdot_5to9(2:end,:);
                      rdot_9to10(2:end,:)];

        dmp_run_4to5{cycle} = r_4to5;
        dmp_run_5to9{cycle} = r_5to9;
        dmp_run_9to10{cycle} = r_9to10;
    end

    % Place each complete assembly cycle after the preceding one.
    t_cycle = t_all + (cycle-1)*t_all(end);
    if cycle > 1
        t_cycle = t_cycle(2:end);
        r_cycle = r_cycle(2:end,:);
        rdot_cycle = rdot_cycle(2:end,:);
    end

    t_part2 = [t_part2; t_cycle(:)]; %#ok<AGROW>
    r_part2 = [r_part2; r_cycle]; %#ok<AGROW>
    rdot_part2 = [rdot_part2; rdot_cycle]; %#ok<AGROW>

    % Nodes are used only as markers in the plots.
    p_cycle = p;
    if cycle > 1
        % B is displaced from P5 to P9.
        %p_cycle(6:10,1:3) = p_cycle(6:10,1:3) + ...
           % ones(5,1) * delta(1:3)';

        % The transfer DMP finishes at P5 with the new orientation.
        %p_cycle(6:10,4) = p_cycle(6:10,4) + delta(4);

        % B is displaced from P5 to P9.
        p_cycle(7:11,1:3) = p_cycle(7:11,1:3) + ...
            ones(5,1) * delta(1:3)';

        % The orientation offset also applies from P5 through P9.
        p_cycle(7:11,4) = p_cycle(7:11,4) + delta(4);

        % rows:  6=P4.5, 7=P5, 8=P6, 9=P7, 10=P8, 11=P9, 12=P10
        %p_cycle(7:11,1:3) = p_cycle(7:11,1:3) + delta(1:3).';
        %p_cycle(7:11,4)   = p_cycle(7:11,4)   + delta(4);

    end

    t_nodes_cycle = t_nodes + (cycle-1)*t_all(end);
    if cycle > 1
        t_nodes_cycle = t_nodes_cycle(2:end);
        p_cycle = p_cycle(2:end,:);
    end

    t_nodes_part2 = [t_nodes_part2; t_nodes_cycle(:)]; %#ok<AGROW>
    p_nodes_part2 = [p_nodes_part2; p_cycle]; %#ok<AGROW>
end

%% Joint coordinates
[q_part2, qdot_part2] = joint_space(r_part2, rdot_part2);

figure; plot(t_part2, rad2deg(q_part2(:,2)));
ylabel('q2 [deg]'); grid on;
yline(180, 'r--'); yline(-180, 'r--');
title('q2 - check singularity margin');

%% PART 2.3 PLOTS - Professional Formatting & Synced Time Axes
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

%% 1. End-effector position (4 components, including phi)
figPos = figure('Name', 'Part 2.3 - End-Effector Position', ...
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
sgtitle('End-Effector Position (orientation included)', ...
    'FontName', 'Helvetica', 'FontWeight', 'bold', ...
    'FontSize', 12, 'Color', 'k', 'Interpreter', 'none');

%% 2. End-effector velocity
figVel = figure('Name', 'Part 2.3 - End-Effector Velocity', ...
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

%% 3. Joint positions
figJointPos = figure('Name', 'Part 2.3 - Joint Positions', ...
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

%% 4. Joint velocities
figJointVel = figure('Name', 'Part 2.3 - Joint Velocities', ...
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

%% 5. DMP Comparison: P4.5 to P5 (Συγχρονισμένος Χρόνος: 3.0s έως 4.5s)
figDmp1 = figure('Name', 'DMP Comparison - P4.5 to P5', ...
    'Color', 'w', 'Renderer', 'painters', ...
    'Units', 'centimeters', 'Position', [2 2 15 13]);
for j = 1:4
    subplot(4,1,j);
    plot(t_seg_4to5, r_all(idx1:idx2, j), 'k--');
    hold on;
    plot(t_seg_4to5, dmp_run_4to5{2}(:,j), 'b');
    plot(t_seg_4to5, dmp_run_4to5{3}(:,j), 'r');
    grid on;
    xlim([t_seg_4to5(1), t_seg_4to5(end)]);
    ylabel(['$' labels_r{j} '$'], 'Interpreter', 'latex');
    if j == 1
        legend({'Training trajectory', 'Simulation 2', 'Simulation 3'}, ...
            'Location', 'best', 'FontName', 'Helvetica', 'FontSize', 8);
    end
end
xlabel('$t\ \mathrm{[s]}$', 'Interpreter', 'latex');
sgtitle('DMP Comparison: P4.5 to P5', ...
    'FontName', 'Helvetica', 'FontWeight', 'bold', ...
    'FontSize', 12, 'Color', 'k', 'Interpreter', 'none');

%% 6. DMP Comparison: P5 to P9 (Συγχρονισμένος Χρόνος: 4.5s έως 10.5s)
figDmp2 = figure('Name', 'DMP Comparison - P5 to P9', ...
    'Color', 'w', 'Renderer', 'painters', ...
    'Units', 'centimeters', 'Position', [2 2 15 13]);
for j = 1:4
    subplot(4,1,j);
    plot(t_seg_5to9, r_all(idx2:idx3, j), 'k--');
    hold on;
    plot(t_seg_5to9, dmp_run_5to9{2}(:,j), 'b');
    plot(t_seg_5to9, dmp_run_5to9{3}(:,j), 'r');
    grid on;
    xlim([t_seg_5to9(1), t_seg_5to9(end)]);
    ylabel(['$' labels_r{j} '$'], 'Interpreter', 'latex');
    if j == 1
        legend({'Training trajectory', 'Simulation 2', 'Simulation 3'}, ...
            'Location', 'best', 'FontName', 'Helvetica', 'FontSize', 8);
    end
end
xlabel('$t\ \mathrm{[s]}$', 'Interpreter', 'latex');
sgtitle('DMP Comparison: P5 to P9', ...
    'FontName', 'Helvetica', 'FontWeight', 'bold', ...
    'FontSize', 12, 'Color', 'k', 'Interpreter', 'none');

%% 7. DMP Comparison: P9 to P10 (Συγχρονισμένος Χρόνος: 10.5s έως 12.0s)
figDmp3 = figure('Name', 'DMP Comparison - P9 to P10', ...
    'Color', 'w', 'Renderer', 'painters', ...
    'Units', 'centimeters', 'Position', [2 2 15 13]);
for j = 1:4
    subplot(4,1,j);
    plot(t_seg_9to10, r_all(idx3:idx4, j), 'k--');
    hold on;
    plot(t_seg_9to10, dmp_run_9to10{2}(:,j), 'b');
    plot(t_seg_9to10, dmp_run_9to10{3}(:,j), 'r');
    grid on;
    xlim([t_seg_9to10(1), t_seg_9to10(end)]);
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

%% 8. End-effector 3D Path
figPath = figure('Name','Part 2.3 - End-effector path', ...
    'Color', 'w', 'Units', 'centimeters', 'Position', [2 2 14 11]);
plot3(r_part2(:,1), r_part2(:,2), r_part2(:,3), 'b', 'LineWidth', 1.4); 
hold on;
plot3(p_nodes_part2(:,1), p_nodes_part2(:,2), p_nodes_part2(:,3), ...
    'ko', 'MarkerSize', 4, 'MarkerFaceColor', 'k');
grid on; axis equal; box on;
xlabel('$x\ \mathrm{[m]}$', 'Interpreter', 'latex'); 
ylabel('$y\ \mathrm{[m]}$', 'Interpreter', 'latex'); 
zlabel('$z\ \mathrm{[m]}$', 'Interpreter', 'latex');
title('Three DMP assembly cycles', 'FontName', 'Helvetica', 'FontSize', 11);

%% Animation
skip = 100;
view(0, 90);
figure('Name','SCARA animation - three DMP cycles');
scara.plot(q_part2(1:skip:end,:), ...
    'workspace', [-2.5 2.5 -2.5 2.5 0 3]);

