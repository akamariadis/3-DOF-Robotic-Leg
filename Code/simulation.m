%% Semester Project: Robotic Mechanism with 3 rotational DOF
% (l0 = l1 = l3 = 0)
close all;
clear; 
clc; 

%% Parameters
% joints lengths (m)
l2 = 0.10;
l4 = 0.30; 
l5 = 0.30;
h = 0.45; % horizontal plane distance (m)
PA = [0.05; -0.15; -h]; % initial stopping point (m)
PB = [0.25;  0.15; -h]; % terminal stop point (m)
T = 4.0; % period (s)
dt = 0.01; % step (s)
t = 0:dt:2*T; % 2 periods
N = length(t);

% inverse kinematics configuration selection
sigma1 = +1; % R23 > 0 -> foot downwards
sigma3 = -1; % q3 < 0 -> knee flexion

%% Memory Reservation
p_des = zeros(3, N);
v_des = zeros(3, N);
q = zeros(3, N);
qd = zeros(3, N);
p_fk = zeros(3, N);
det_Jv = zeros(1, N);

%% Main Simulation Loop
for k = 1:N
    tp = mod(t(k), T);
    if tp <= T/2
        tau = 2*tp / T;
        s = 3*tau^2 - 2*tau^3;
        sd = (12/T) * (tau - tau^2);
    else
        tau = 2*(tp - T/2) / T;
        s = 1 - (3*tau^2 - 2*tau^3);
        sd = -(12/T) * (tau - tau^2);
    end

    p = PA + s * (PB - PA);
    v = sd * (PB - PA);
    p_des(:, k) = p;
    v_des(:, k) = v;

    % inverse kinematics
    x = p(1);
    y = p(2);
    z = p(3);
    R23 = sigma1 * sqrt(x^2 + z^2 - l2^2);
    q1 = atan2(R23*x + l2*z, l2*x - R23*z);
    c3 = (x^2 + y^2 + z^2 - l2^2 - l4^2 - l5^2) / (2*l4*l5);
    s3 = sigma3 * sqrt(1 - c3^2);
    q3 = atan2(s3, c3);
    q2 = atan2((l4 + l5*c3)*y - l5*s3*R23, (l4 + l5*c3)*R23 + l5*s3*y);
    q(:, k) = [q1; q2; q3];

    % jacobian & inverse differential kinematics
    c1 = cos(q1);
    s1 = sin(q1);
    c2 = cos(q2);
    s2 = sin(q2);
    c23 = cos(q2 + q3);
    s23 = sin(q2 + q3);
    R23_f = l4*c2 + l5*c23;
    Y23_f = l4*s2 + l5*s23;
    Jv = [-l2*s1 + R23_f*c1,  -Y23_f*s1,  -l5*s23*s1;
           0,                  R23_f,      l5*c23;
           l2*c1 + R23_f*s1,   Y23_f*c1,   l5*s23*c1];
    det_Jv(k) = det(Jv);
    qd(:, k) = Jv \ v;

    % verification with forward kinematics
    p_fk(:, k) = [l2*c1 + R23_f*s1; Y23_f; l2*s1 - R23_f*c1];
end

%% Numerical verification checks
err_fk = vecnorm(p_des - p_fk);
qd_num = gradient(q, dt);
err_qd = max(abs(qd - qd_num), [], 'all');
fprintf('Verification Checks \n');
fprintf('Maximum Positional Error IK - FK: %.3e m\n', max(err_fk));
fprintf('Maximum Deviation qd vs numerical diff: %.3e rad/s\n', err_qd);
fprintf('Range |det(Jv)|: [%.4f, %.4f]\n', min(abs(det_Jv)), max(abs(det_Jv)));
fprintf('Range |q3|: [%.2f, %.2f] deg\n', min(abs(rad2deg(q(3,:)))), max(abs(rad2deg(q(3,:)))));

%% PLOT 1 -> End-Effector Position & Linear Velocity
f1 = figure('Name','Desired End-Effector Trajectory','Color','w','Position',[100 100 820 560]);
apply_light_style(f1);
subplot(2,1,1);
plot(t, p_des(1,:), 'r-', t, p_des(2,:), 'g-', t, p_des(3,:), 'b-', 'LineWidth', 1.6);
grid on;
xlabel('Time $t$ (s)', 'Interpreter', 'latex', 'Color', 'k');
ylabel('Position (m)', 'Interpreter', 'latex', 'Color', 'k');
legend('$p_{Ex}$', '$p_{Ey}$', '$p_{Ez}$', 'Interpreter', 'latex', ...
       'Location', 'eastoutside', 'TextColor', 'k', 'Color', 'w');
title('Desired End-Effector Position $p_E(t)$', 'Interpreter', 'latex', 'Color', 'k');
set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');
subplot(2,1,2);
plot(t, v_des(1,:), 'r-', t, v_des(2,:), 'g-', t, v_des(3,:), 'b-', 'LineWidth', 1.6);
grid on;
xlabel('Time $t$ (s)', 'Interpreter', 'latex', 'Color', 'k');
ylabel('Velocity (m/s)', 'Interpreter', 'latex', 'Color', 'k');
legend('$v_{Ex}$', '$v_{Ey}$', '$v_{Ez}$', 'Interpreter', 'latex', ...
       'Location', 'eastoutside', 'TextColor', 'k', 'Color', 'w');
title('Desired End-Effector Linear Velocity $\dot{p}_E(t)$', 'Interpreter', 'latex', 'Color', 'k');
set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');
exportgraphics(f1, 'fig_end_effector.png', 'Resolution', 300, 'BackgroundColor', 'white');

%% PLOT 2 -> Joint Angles & Angular Velocities
f2 = figure('Name','Joint Variables','Color','w','Position',[140 100 820 560]);
apply_light_style(f2);
subplot(2,1,1);
plot(t, rad2deg(q(1,:)), 'r-', t, rad2deg(q(2,:)), 'g-', t, rad2deg(q(3,:)), 'b-', 'LineWidth', 1.6);
grid on;
xlabel('Time $t$ (s)', 'Interpreter', 'latex', 'Color', 'k');
ylabel('Angle (deg)', 'Interpreter', 'latex', 'Color', 'k');
legend('$q_1$', '$q_2$', '$q_3$', 'Interpreter', 'latex', ...
       'Location', 'eastoutside', 'TextColor', 'k', 'Color', 'w');
title('Joint Rotation Angles $q(t)$', 'Interpreter', 'latex', 'Color', 'k');
set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');
subplot(2,1,2);
plot(t, qd(1,:), 'r-', t, qd(2,:), 'g-', t, qd(3,:), 'b-', 'LineWidth', 1.6);
grid on;
xlabel('Time $t$ (s)', 'Interpreter', 'latex', 'Color', 'k');
ylabel('Angular Velocity (rad/s)', 'Interpreter', 'latex', 'Color', 'k');
legend('$\dot{q}_1$', '$\dot{q}_2$', '$\dot{q}_3$', 'Interpreter', 'latex', ...
       'Location', 'eastoutside', 'TextColor', 'k', 'Color', 'w');
title('Joint Angular Velocities $\dot{q}(t)$', 'Interpreter', 'latex', 'Color', 'k');
set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');
exportgraphics(f2, 'fig_joints.png', 'Resolution', 300, 'BackgroundColor', 'white');

%% PLOT 3 -> 3D Stroboscopic Motion Diagram (PA -> PB)
f3 = figure('Name','Motion Diagram 3D','Color','w','Position',[180 100 760 580]);
apply_light_style(f3);
hold on;
grid on;
axis equal;
plot3([PA(1) PB(1)], [PA(2) PB(2)], [PA(3) PB(3)], 'k--', 'LineWidth', 2.2);
idx_half = round((T/2)/dt) + 1;
idx_list = round(linspace(1, idx_half, 10));
cmap = parula(length(idx_list));
for i = 1:length(idx_list)
    k = idx_list(i);
    pts = get_chain_points(q(:, k), l2, l4, l5);
    plot3(pts(1,:), pts(2,:), pts(3,:), '-o', 'Color', cmap(i,:), ...
          'LineWidth', 1.8, 'MarkerSize', 5, 'MarkerFaceColor', cmap(i,:));
end
plot3(PA(1), PA(2), PA(3), 'gs', 'MarkerSize', 9, 'MarkerFaceColor', 'g');
plot3(PB(1), PB(2), PB(3), 'rs', 'MarkerSize', 9, 'MarkerFaceColor', 'r');
text(PA(1), PA(2)-0.02, PA(3)-0.03, '$P_A$', 'Interpreter', 'latex', 'FontSize', 12, 'Color', 'k');
text(PB(1), PB(2)+0.01, PB(3)-0.03, '$P_B$', 'Interpreter', 'latex', 'FontSize', 12, 'Color', 'k');
plot3(0, 0, 0, 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'k');
text(0, 0, 0.03, '$O_0$', 'Interpreter', 'latex', 'FontSize', 12, 'Color', 'k');
xlabel('$x_0$ (m)', 'Interpreter', 'latex', 'Color', 'k');
ylabel('$y_0$ (m)', 'Interpreter', 'latex', 'Color', 'k');
zlabel('$z_0$ (m)', 'Interpreter', 'latex', 'Color', 'k');
title('Time Sequence of Kinematic Chain Configurations ($P_A \rightarrow P_B$)', ...
      'Interpreter', 'latex', 'Color', 'k');
set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k', 'ZColor', 'k');
view(132, 24);
exportgraphics(f3, 'fig_motion_3d.png', 'Resolution', 300, 'BackgroundColor', 'white');

%% PLOT 4 -> Extra Verification Diagram det(Jv) + Velocities Comparison
f4 = figure('Name','Numerical Verification','Color','w','Position',[220 100 820 520]);
apply_light_style(f4);
subplot(2,1,1);
plot(t, det_Jv, 'b-', 'LineWidth', 1.6);
hold on;
yline(0, 'r--', 'LineWidth', 1.2);
grid on;
xlabel('Time $t$ (s)', 'Interpreter', 'latex', 'Color', 'k');
ylabel('$\det(J_v)$', 'Interpreter', 'latex', 'Color', 'k');
title('Jacobian Determinant $\det(J_v(t))$', 'Interpreter', 'latex', 'Color', 'k');
set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');
subplot(2,1,2);
plot(t, qd(1,:) - qd_num(1,:), 'r-', ...
     t, qd(2,:) - qd_num(2,:), 'g-', ...
     t, qd(3,:) - qd_num(3,:), 'b-', 'LineWidth', 1.3);
grid on;
xlabel('Time $t$ (s)', 'Interpreter', 'latex', 'Color', 'k');
ylabel('Error (rad/s)', 'Interpreter', 'latex', 'Color', 'k');
legend('$\Delta\dot{q}_1$', '$\Delta\dot{q}_2$', '$\Delta\dot{q}_3$', ...
       'Interpreter', 'latex', 'Location', 'eastoutside', 'TextColor', 'k', 'Color', 'w');
title('Discrepancy between Analytical ($J_v^{-1}\dot{p}_E$) and Numerical Joint Velocities', ...
      'Interpreter', 'latex', 'Color', 'k');
set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');
exportgraphics(f4, 'fig_verification.png', 'Resolution', 300, 'BackgroundColor', 'white');

%% Function for joint coordinates -> l0 = l1 = l3 = 0
function pts = get_chain_points(q_vec, l2, l4, l5)
    q1 = q_vec(1); 
    q2 = q_vec(2); 
    q3 = q_vec(3);
    c1 = cos(q1);
    s1 = sin(q1);
    c2 = cos(q2); 
    s2 = sin(q2);
    c23 = cos(q2 + q3); 
    s23 = sin(q2 + q3);
    P0 = [0; 0; 0];
    P2 = [l2*c1; 0; l2*s1];
    P3 = [l2*c1 + l4*c2*s1; l4*s2; l2*s1 - l4*c2*c1];
    PE = [l2*c1 + (l4*c2 + l5*c23)*s1; l4*s2 + l5*s23; l2*s1 - (l4*c2 + l5*c23)*c1];
    pts = [P0, P2, P3, PE];
end

function apply_light_style(fig)

% Forces light theme on MATLAB R2025a+ (ignored safely on older versions)
try
    theme(fig, 'light');
catch
end
end