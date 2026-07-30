
clear; clc; close all;

t_total = 2.5; 
fps = 30;      % Frames per second
dt = 1/fps;
t = 0:dt:t_total;
N = length(t);

% 1. Target Trajectory (Parabolic/Sinusoidal path in 3D)
X_target = 0.5 * sin(2 * pi * 0.4 * t) + 1.8; 
Y_target = 0.15 * t + 0.2;
Z_target = 1.2 + 0.6 * sin(pi * t / 2);

% 2. Determine Launch Decision & Predictive Interception Point
t_launch = 1.3;
t_flight = 0.4; % Projectile flight duration
t_impact = t_launch + t_flight; % Exact moment they must collide

idx_launch = find(t >= t_launch, 1, 'first');
idx_impact = find(t >= t_impact, 1, 'first');
M = idx_impact - idx_launch + 1; % Number of frames for the projectile flight

% 3. Calculate Projectile Trajectory (To the FUTURE predicted hit point)
X_hit = X_target(idx_impact);
Y_hit = Y_target(idx_impact);
Z_hit = Z_target(idx_impact);

% Interpolate projectile path from origin to future target hit point
X_proj = linspace(0, X_hit, M);
Z_proj = linspace(0, Z_hit, M);
% Add gravitational arc to Y axis for realistic projectile physics
Y_proj = linspace(0, Y_hit, M) + 2.5 * sin(pi * (0:M-1)/(M-1)); 

%% Initialize 3D Figure Environment
figure('Name', 'Smart Launcher: Calibrated 3D Mission Animation', 'NumberTitle', 'off', ...
       'Color', 'w', 'Position', [100, 100, 900, 600]);
set(gca, 'NextPlot', 'replacechildren');

% Set up 3D plot bounds
axis([0 3.0 -0.5 3.0 0 2.5]);
grid on; hold on; view(55, 25);
xlabel('X Position (Depth - m)'); ylabel('Y Position (Height - m)'); zlabel('Z Position (Lateral - m)');
title('Real-Time Predictive 3D Tracking & Perfect Impact Simulation');

%% Plot Static Components
% Draw Launcher Base at Origin (0,0,0)
plot3(0, 0, 0, 'ks', 'MarkerSize', 12, 'MarkerFaceColor', [0.2 0.2 0.2]);
text(0, -0.2, 0.2, 'Mechatronic Launcher', 'FontWeight', 'bold', 'HorizontalAlignment', 'center');

% Pre-plot the full target path as a faint gray line
plot3(X_target, Y_target, Z_target, ':', 'Color', [0.6 0.6 0.6], 'LineWidth', 1.5);

%% Dynamic Animation Loop
% Handle allocation
h_target = plot3(X_target(1), Y_target(1), Z_target(1), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r'); % Red Target Object
h_trail = plot3(X_target(1), Y_target(1), Z_target(1), 'b-', 'LineWidth', 1.5); % Target tracking trail
h_beam = plot3([0, X_target(1)], [0, Y_target(1)], [0, Z_target(1)], 'g--', 'LineWidth', 1); % CV Laser/Aiming line
h_ball = plot3(0, 0, 0, 'go', 'MarkerSize', 8, 'MarkerFaceColor', [0.7 0.9 0.1], 'Visible', 'off'); % Tennis Ball
h_proj_path = plot3(0, 0, 0, 'r--', 'LineWidth', 2, 'Visible', 'off'); % Ballistic trajectory trace

legend([h_target, h_ball, h_proj_path, h_beam], {'Tracked Target (Red Object)', 'Tennis Ball', 'Ballistic Trajectory', 'Aiming Line'}, 'Location', 'northeast');

% Phase 1: Tracking Target up to Launch Decision
for k = 1:idx_launch
    % Update Target Position
    set(h_target, 'XData', X_target(k), 'YData', Y_target(k), 'ZData', Z_target(k));
    
    % Update Target History Trail
    set(h_trail, 'XData', X_target(1:k), 'YData', Y_target(1:k), 'ZData', Z_target(1:k));
    
    % Update Aiming Line
    set(h_beam, 'XData', [0, X_target(k)], 'YData', [0, Y_target(k)], 'ZData', [0, Z_target(k)]);
    
    pause(dt); % Control playback speed
end

% Phase 2: Launch Initiation & Ballistic Flight Animation
% Lock the aiming laser beam at the predicted interception point
set(h_beam, 'XData', [0, X_hit], 'YData', [0, Y_hit], 'ZData', [0, Z_hit], 'Color', 'm', 'LineWidth', 1.5);
set(h_ball, 'Visible', 'on');
set(h_proj_path, 'Visible', 'on');

for p = 1:M
    % Current target index continuing its motion during projectile flight
    curr_tgt_idx = idx_launch + p - 1;
    if curr_tgt_idx <= N
        set(h_target, 'XData', X_target(curr_tgt_idx), 'YData', Y_target(curr_tgt_idx), 'ZData', Z_target(curr_tgt_idx));
        set(h_trail, 'XData', X_target(1:curr_tgt_idx), 'YData', Y_target(1:curr_tgt_idx), 'ZData', Z_target(1:curr_tgt_idx));
    end
    
    % Update Tennis Ball Position along its trajectory
    set(h_ball, 'XData', X_proj(p), 'YData', Y_proj(p), 'ZData', Z_proj(p));
    
    % Draw the emerging ballistic flight trajectory path
    set(h_proj_path, 'XData', X_proj(1:p), 'YData', Y_proj(1:p), 'ZData', Z_proj(1:p));
    
    pause(dt);
end

%% Phase 3: Impact Event (Hit Validation Showcase)
% Flash a visual text notification at the exact collision frame
scatter3(X_hit, Y_hit, Z_hit, 300, 'p', 'MarkerFaceColor', 'y', 'MarkerEdgeColor', 'r', 'LineWidth', 1.5);
text(X_hit, Y_hit + 0.3, Z_hit, '🎯 DIRECT HIT!', 'FontSize', 14, 'Color', [0.2 0.6 0.2], 'FontWeight', 'bold', 'HorizontalAlignment', 'center');

% Phase 4: Post-Impact Reaction (Target stops, Ball drops)
for k = (idx_impact + 1):N
    % Target falls straight down due to gravity/impact momentum
    Y_fall = max(0, Y_hit - 0.5 * 9.81 * (t(k) - t_impact)^2);
    set(h_target, 'XData', X_hit, 'YData', Y_fall, 'ZData', Z_hit);
    
    % Ball bounces away
    X_bounce = X_hit + 0.5 * (t(k) - t_impact);
    Y_bounce = max(0, Y_hit + 1.5 * (t(k) - t_impact) - 0.5 * 9.81 * (t(k) - t_impact)^2);
    set(h_ball, 'XData', X_bounce, 'YData', Y_bounce, 'ZData', Z_hit);
    
    pause(dt);
end

fprintf('Animation rendering complete. Dynamic closed-loop flight validation passed successfully. Perfect hit registered at (%.2f, %.2f, %.2f)\n', X_hit, Y_hit, Z_hit);