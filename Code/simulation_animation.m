% 3D animation & .mp4 export only (l0 = l1 = l3 = 0)
close all;
clear;
clc;

l2 = 0.10;
l4 = 0.30;
l5 = 0.30;
h = 0.45;
PA = [0.05; -0.15; -h];
PB = [0.25;  0.15; -h];
T = 4.0;
dt = 0.01;
t = 0:dt:T;
N = length(t);
sigma1 = +1;
sigma3 = -1;

q = zeros(3, N);

for k = 1:N
    tp = mod(t(k), T);
    if tp <= T/2
        tau = 2*tp / T;
        s = 3*tau^2 - 2*tau^3;
    else
        tau = 2*(tp - T/2) / T;
        s = 1 - (3*tau^2 - 2*tau^3);
    end

    p = PA + s * (PB - PA);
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
end

% 3D animation & .mp4 export (25 FPS)
step = 4;
fps = round(1 / (step * dt));
video_name = 'robot_leg_animation.mp4';
v_writer = VideoWriter(video_name, 'MPEG-4');
v_writer.FrameRate = fps;
v_writer.Quality = 95;
open(v_writer);

f = figure('Name', '3D Animation of 3-DOF Robotic Leg', ...
           'Color', 'w', ...
           'Position', [100 100 800 600], ...
           'Resize', 'off'); % fixed size for VideoWriter
hold on;
grid on;
axis equal;
xlim([-0.15 0.35]);
ylim([-0.30 0.30]);
zlim([-0.55 0.10]);
axis manual; % Lock axes so frame never jitters
xlabel('x_0 (m)');
ylabel('y_0 (m)');
zlabel('z_0 (m)');
view(132, 24);

% static reference path and key points
plot3([PA(1) PB(1)], [PA(2) PB(2)], [PA(3) PB(3)], 'k--', 'LineWidth', 1.8);
plot3(0, 0, 0, 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'k');
plot3(PA(1), PA(2), PA(3), 'gs', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
plot3(PB(1), PB(2), PB(3), 'rs', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
text(0, 0, 0.03, 'O_0', 'FontWeight', 'bold');
text(PA(1), PA(2)-0.02, PA(3)-0.03, 'P_A', 'FontWeight', 'bold');
text(PB(1), PB(2)+0.01, PB(3)-0.03, 'P_B', 'FontWeight', 'bold');

h_arm = plot3(nan, nan, nan, '-ob', 'LineWidth', 2.5, ...
              'MarkerSize', 7, 'MarkerFaceColor', 'r');
h_tip = animatedline('Color', [0.85 0.33 0.10], 'LineWidth', 1.8);

for k = 1:step:N
    pts = get_chain_points(q(:, k), l2, l4, l5);
    set(h_arm, 'XData', pts(1,:), 'YData', pts(2,:), 'ZData', pts(3,:));
    addpoints(h_tip, pts(1,4), pts(2,4), pts(3,4));
    title(sprintf('3-DOF Robotic Leg Kinematic Simulation — t = %.2f s', t(k)));
    drawnow;
    writeVideo(v_writer, getframe(f));
end

close(v_writer);
fprintf('Animation successfully exported to %s\n', video_name);

%% Function for joint coordinates -> l0 = l1 = l3 = 0
function pts = get_chain_points(q_vec, l2, l4, l5)
    q1  = q_vec(1);
    q2  = q_vec(2);
    q3  = q_vec(3);
    c1  = cos(q1);
    s1  = sin(q1);
    c2  = cos(q2);
    s2  = sin(q2);
    c23 = cos(q2 + q3);
    s23 = sin(q2 + q3);

    P0 = [0; 0; 0];
    P2 = [l2*c1; 0; l2*s1];
    P3 = [l2*c1 + l4*c2*s1; l4*s2; l2*s1 - l4*c2*c1];
    PE = [l2*c1 + (l4*c2 + l5*c23)*s1; l4*s2 + l5*s23; l2*s1 - (l4*c2 + l5*c23)*c1];
    pts = [P0, P2, P3, PE];
end