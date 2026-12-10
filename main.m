%% 
% Multi-Agent Simulation with Low-Friction Area
% 4 mobile vehicles in configurable square space
% Circular low-friction area: center (4,3), radius 1m

clear; clc; close all;
clear leader_control leader_control_ref update_exponential_disturbance_centers;

% Expose controller logs in the script workspace and reset on each run.
global eta_p_history
eta_p_history = zeros(0, 6); % [time, eta_x, eta_y, p_x_x, p_x_y, xi]

%% Scenario Parameters
 % true: raw current-sample benchmark; false: exponential memory
switch_control = 1; %% 0:benchmark. 1: my control, 2: switch control 3: adaptive control

if switch_control == 0
    USE_BENCHMARK = 1;
else
    USE_BENCHMARK = 0;
end
space_x_limits = [0, 12];   % Workspace x display range (m)
space_y_limits = [-5, 5];   % Workspace y display range (m)
space_size = space_x_limits(2) - space_x_limits(1);
friction_center1 = [3, 2.5];  % Center of low-friction area 1
friction_radius1 = 1.0;       % Radius of low-friction area 1 (m)
friction_center2 = [4.5, 1.5];  % Center of low-friction area 2
friction_radius2 = 0.5;       % Radius of low-friction area 2 (m)

%% Vehicle Parameters
num_vehicles = 4;
l = 0.01; % Wheelbase length (m)

% Disturbance reference values
ref_eta_v = 0.2;
ref_miu = 0.02;

% Desired square formation with 1m spacing.
% The leader/reference trajectory uses this template.
desired_formation_positions = [
     0.5, 1.5, 0;   % Vehicle 1
     1.5, 1.5, 0;   % Vehicle 2
     1.5, 2.5, 0;   % Vehicle 3
     0.5, 2.5, 0;   % Vehicle 4
];

% Actual initial positions are slightly offset from the desired square.
initial_positions = [
     0.45, 1.52, 0;   % Vehicle 1
     1.43, 1.46, 0;   % Vehicle 2
     1.52, 2.53, 0;   % Vehicle 3
     0.53, 2.43, 0;   % Vehicle 4
];

initial_positions_ob = initial_positions;
initial_positions_ob(:, 1) = initial_positions_ob(:, 1) + l * cos(initial_positions(:, 3));
initial_positions_ob(:, 2) = initial_positions_ob(:, 2) + l * sin(initial_positions(:, 3));

%% Simulation Parameters
dt = 0.01;  % Time step (s)
t_end = 200;  % Simulation end time (s)
time = 0:dt:t_end;
num_steps = length(time);

%% Initialize State History
% Each vehicle: [x, y, theta]
X_history = zeros(num_vehicles, 3, num_steps);
X_history(:, :, 1) = initial_positions;

% Disturbance history
disturbance_history = zeros(num_vehicles, 3, num_steps);
disturbance_xy_history = zeros(num_vehicles, 2, num_steps);

%% Initialize Observer States
% Observer estimates: X_i1_hat = [x_hat, y_hat], X_i2_hat = [vx_hat, vy_hat]
X_i1_hat = zeros(num_vehicles, 2, num_steps);  % Position estimates
X_i2_hat = zeros(num_vehicles, 2, num_steps);  % Velocity estimates
% Filtered disturbance for controller feedback; retain raw observer states.
X_i2_hat_filtered = zeros(num_vehicles, 2, num_steps);
tau_f = 0.05; % Low-pass time constant (s).
alpha_f = exp(-dt / tau_f);

% Initialize observer with initial positions
for i = 1:num_vehicles
    X_i1_hat(i, :, 1) = initial_positions_ob(i, 1:2);
    X_i2_hat(i, :, 1) = [0, 0];  % Initial velocity estimate
end

% Control history: [v, w] for each vehicle
control_history = zeros(num_vehicles, 2, num_steps);
% Separate hysteresis/envelope state for each vehicle; reset on every run.
swcontrol_state = cell(num_vehicles, 1);
% ECC 2016 vanishing-potential controller, independent per-vehicle envelope.
swcontrol2_state = cell(num_vehicles, 1);
% EAPPCC saturation detector state, independent per vehicle and reset per run.
adaptivecontrol_state = cell(num_vehicles, 1);
% Design assumption: use workspace extents as look-ahead output constraints.
% These constrain q=[x+l*cos(theta);y+l*sin(theta)], not the vehicle footprint.
adaptivecontrol_limits = [space_x_limits; space_y_limits];

% Track when vehicles enter friction area
flag_time1 = zeros(num_vehicles, 1);
in_friction_area1 = false(num_vehicles, 1);
flag_time2 = zeros(num_vehicles, 1);
in_friction_area2 = false(num_vehicles, 1);

%% Initialize Communication Module
comm = communication();

%% Initialize Decision-Making Module
dm = decision_making(num_vehicles);

% All followers are supplied from t=0, including zero-disturbance samples.
obs_ids = 1:num_vehicles;
obs_pos = initial_positions(:,1:2).';
obs_d = zeros(2,num_vehicles);
obs_heading = initial_positions(:,3).';
obs_vw = zeros(2,num_vehicles); % Previously applied follower actuator commands

% One memory per follower; positive remembered magnitudes g contribute CBFs.
disturbance_memory_state = struct([]);
leader_cbf_count = zeros(1,num_steps-1);
leader_qp_exitflag = nan(1,num_steps-1);
leader_qp_fallback = false(1,num_steps-1);
leader_cbf_violation = zeros(1,num_steps-1);
leader_soft_cbf_slack = nan(1,num_steps-1);
leader_soft_cbf_deficit = zeros(1,num_steps-1);
leader_soft_cbf_violation = nan(1,num_steps-1);
leader_input_violation = zeros(1,num_steps-1);
leader_min_h0 = nan(1,num_steps-1);
leader_input_reference_id = nan(1,num_steps-1);
leader_input_reference_heading = nan(1,num_steps-1);
leader_input_reference_undisturbed = false(1,num_steps-1);
leader_reference_vw = nan(2,num_steps-1);

%% Initialize Virtual Leader
% Leader starts at the center of the desired square formation.
leader_initial = mean(desired_formation_positions(:, 1:2), 1);
v_leader = 0.1;  % Leader velocity (m/s)
theta_leader = 0;  % Leader moves in positive x direction
manual_leader = 0;  % true = direct goal control, false = hard/soft CBF QP

% Fixed target point
p_ref = [10; 2];
goal_tolerance = 0.01; % Stop within this distance of the leader goal (m).
goal_reached = false;

% Leader state history (single integrator: [x; y])
X_leader = zeros(2, num_steps);
X_leader(:, 1) = leader_initial';

% Formation offsets remain square even though actual vehicle starts are random.
formation_offset = desired_formation_positions(:, 1:2) - leader_initial;

% Reference trajectory history
X_ref = zeros(num_vehicles, 3, num_steps);

% Leader velocity history
leader_v_history = zeros(2, num_steps);  % [vx; vy]

%% Setup Real-Time Visualization
figure('Position', [100, 100, 1400, 900]);
t = tiledlayout(3, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

% Spatial plot (left panel, spans both rows)
ax_spatial = nexttile([3, 2]);
hold(ax_spatial, 'on'); grid(ax_spatial, 'on'); axis(ax_spatial, 'equal');
title(ax_spatial, 'Real-Time Vehicle Simulation');
xlabel(ax_spatial, 'X (m)'); ylabel(ax_spatial, 'Y (m)');
xlim(ax_spatial, space_x_limits); ylim(ax_spatial, space_y_limits);

% Contour grid for disturbance field
cont_n = 60;  % grid resolution
cont_levels = 12;

% --- Low-friction area 1: contour plot ---
[cx1, cy1] = meshgrid(linspace(friction_center1(1)-friction_radius1, friction_center1(1)+friction_radius1, cont_n), ...
                      linspace(friction_center1(2)-friction_radius1, friction_center1(2)+friction_radius1, cont_n));
cr1 = sqrt((cx1 - friction_center1(1)).^2 + (cy1 - friction_center1(2)).^2);  % distance from center
in1 = cr1 <= friction_radius1;
cz1 = NaN(size(cx1));
cz1(in1) = ref_eta_v * eta_v_mound(cr1(in1) / friction_radius1);
contourf(ax_spatial, cx1, cy1, cz1, cont_levels, 'LineColor', [0.6 0.6 0.3]);
text(ax_spatial, friction_center1(1), friction_center1(2), 'Low Friction 1', ...
     'HorizontalAlignment', 'center', 'FontSize', 10, 'Color', [0.5 0.5 0]);

% --- Low-friction area 2: contour plot ---
[cx2, cy2] = meshgrid(linspace(friction_center2(1)-friction_radius2, friction_center2(1)+friction_radius2, cont_n), ...
                      linspace(friction_center2(2)-friction_radius2, friction_center2(2)+friction_radius2, cont_n));
cr2 = sqrt((cx2 - friction_center2(1)).^2 + (cy2 - friction_center2(2)).^2);
in2 = cr2 <= friction_radius2;
cz2 = NaN(size(cx2));
cz2(in2) = ref_eta_v * eta_v_edge_to_center(cr2(in2) / friction_radius2);
contourf(ax_spatial, cx2, cy2, cz2, cont_levels, 'LineColor', [0.6 0.3 0.3]);
text(ax_spatial, friction_center2(1), friction_center2(2), 'Low Friction 2', ...
     'HorizontalAlignment', 'center', 'FontSize', 10, 'Color', [0.5 0 0]);

% Initialize vehicle plots in spatial view
colors = ['r', 'b', 'g', 'm'];
vehicle_plots = cell(num_vehicles, 1);
trajectory_plots = cell(num_vehicles, 1);

for i = 1:num_vehicles
    vehicle_plots{i} = plot(ax_spatial, initial_positions(i, 1), initial_positions(i, 2), ...
        [colors(i), 'o'], 'MarkerSize', 12, 'MarkerFaceColor', colors(i), ...
        'DisplayName', ['Vehicle ', num2str(i)]);
    trajectory_plots{i} = plot(ax_spatial, initial_positions(i, 1), initial_positions(i, 2), ...
        colors(i), 'LineWidth', 1.5);
end

leader_plot = plot(ax_spatial, X_leader(1, 1), X_leader(2, 1), 'ko', 'MarkerSize', 15, ...
    'MarkerFaceColor', 'k', 'DisplayName', 'Leader');
legend(ax_spatial, 'Location', 'northeast');

% Leader velocity plot
ax_leader_v = nexttile;
hold(ax_leader_v, 'on'); grid(ax_leader_v, 'on');
title(ax_leader_v, 'Leader Velocity (m/s)');
xlabel(ax_leader_v, 'Time (s)'); ylabel(ax_leader_v, 'Velocity (m/s)');
xlim(ax_leader_v, [0, t_end]);
leader_vx_plot = plot(ax_leader_v, time(1), 0, 'r-', 'LineWidth', 1.5, 'DisplayName', 'v_x');
leader_vy_plot = plot(ax_leader_v, time(1), 0, 'b-', 'LineWidth', 1.5, 'DisplayName', 'v_y');
legend(ax_leader_v, 'Location', 'best');

% Control variable plot: linear velocity v
ax_v = nexttile;
hold(ax_v, 'on'); grid(ax_v, 'on');
title(ax_v, 'Linear Velocity v (m/s)');
xlabel(ax_v, 'Time (s)'); ylabel(ax_v, 'v (m/s)');
xlim(ax_v, [0, t_end]);
v_plots = cell(num_vehicles, 1);
for i = 1:num_vehicles
    v_plots{i} = plot(ax_v, time(1), 0, colors(i), 'LineWidth', 1.5, ...
        'DisplayName', ['Vehicle ', num2str(i)]);
end
legend(ax_v, 'Location', 'best');

% Angular velocity plot
ax_w = nexttile;
hold(ax_w, 'on'); grid(ax_w, 'on');
title(ax_w, 'Angular Velocity w (rad/s)');
xlabel(ax_w, 'Time (s)'); ylabel(ax_w, 'w (rad/s)');
xlim(ax_w, [0, t_end]);
w_plots = cell(num_vehicles, 1);
for i = 1:num_vehicles
    w_plots{i} = plot(ax_w, time(1), 0, colors(i), 'LineWidth', 1.5, ...
        'DisplayName', ['Vehicle ', num2str(i)]);
end
legend(ax_w, 'Location', 'best');

plot_update_interval = 10;

%% Main Simulation Loop
for k = 1:num_steps-1
    t_now = time(k);

    % Update leader state (single integrator dynamics)
    leader_pos = X_leader(1:2, k);
    if USE_BENCHMARK
        % B(theta) describes the offset point, so use its current position.
        obs_offset_pos=obs_pos+l*[cos(obs_heading);sin(obs_heading)];
        [v_cmd, disturbance_memory_state, leader_qp_info] = ...
            leader_control_ref(leader_pos,p_ref,obs_offset_pos,obs_d,obs_ids, ...
            0.1,0.1,v_leader,manual_leader,t_now,obs_heading,l,obs_vw);
    else
        [v_cmd, disturbance_memory_state, leader_qp_info] = ...
            leader_control(leader_pos,p_ref,obs_pos,obs_d,obs_ids, ...
            0.1,0.1,v_leader,manual_leader,t_now,obs_heading,l);
    end
    leader_cbf_count(k) = leader_qp_info.cbf_count;
    leader_qp_exitflag(k) = leader_qp_info.exitflag;
    leader_qp_fallback(k) = leader_qp_info.used_fallback;
    leader_cbf_violation(k) = leader_qp_info.max_cbf_violation;
    leader_soft_cbf_slack(k) = leader_qp_info.soft_cbf_slack;
    leader_soft_cbf_deficit(k) = leader_qp_info.soft_cbf_deficit;
    leader_soft_cbf_violation(k) = leader_qp_info.max_soft_cbf_violation;
    leader_input_violation(k) = leader_qp_info.max_input_violation;
    leader_input_reference_id(k) = leader_qp_info.input_constraints.follower_id;
    leader_input_reference_heading(k) = leader_qp_info.input_constraints.heading;
    leader_input_reference_undisturbed(k) = leader_qp_info.input_constraints.is_undisturbed;
    leader_reference_vw(:,k) = leader_qp_info.reference_vw;
    if ~isempty(leader_qp_info.h0)
        leader_min_h0(k) = min(leader_qp_info.h0);
    end
    X_leader(1:2, k+1) = leader_pos + v_cmd * dt;
    leader_v_history(:, k) = v_cmd;

    % Compute reference for each vehicle based on current leader position
    for i = 1:num_vehicles
        X_ref(i, 1, k) = X_leader(1, k) + formation_offset(i, 1);
        X_ref(i, 2, k) = X_leader(2, k) + formation_offset(i, 2);
        X_ref(i, 3, k) = theta_leader;
    end

    for i = 1:num_vehicles
        % Current state
        x_current = X_history(i, :, k)';

        % Check if vehicle is in low-friction area 1 or 2
        pos = x_current(1:2);
        dist_to_center1 = norm(pos - friction_center1');
        dist_to_center2 = norm(pos - friction_center2');

        % Track entry into friction areas
        was_in_friction1 = in_friction_area1(i);
        was_in_friction2 = in_friction_area2(i);
        in_friction_area1(i) = (dist_to_center1 <= friction_radius1);
        in_friction_area2(i) = (dist_to_center2 <= friction_radius2);

        % Record time when entering friction area 1
        if in_friction_area1(i) && ~was_in_friction1
            flag_time1(i) = t_now;
        end
        % Record time when entering friction area 2
        if in_friction_area2(i) && ~was_in_friction2
            flag_time2(i) = t_now;
        end

        % Resolve which friction zone the vehicle is in
        if in_friction_area1(i)
            dist_to_center = dist_to_center1;
            zone_radius    = friction_radius1;
            active_flag    = flag_time1(i);
        elseif in_friction_area2(i)
            dist_to_center = dist_to_center2;
            zone_radius    = friction_radius2;
            active_flag    = flag_time2(i);
        else
            dist_to_center = 0;
            zone_radius    = 1;
            active_flag    = 0;
        end

        if in_friction_area1(i) || in_friction_area2(i)
            f = 1;
            r_norm = dist_to_center / zone_radius;  % 0=center, 1=edge
            if in_friction_area1(i)
                eta_v = ref_eta_v * eta_v_mound(r_norm);
            else
                eta_v = ref_eta_v * eta_v_edge_to_center(r_norm);
            end
            eta_w = 0.0;
            % miu = ref_miu * sin(2*pi*f*(time(k) - active_flag));
            miu = 0;
        else
            % Outside — normal friction
            eta_v = 0;
            eta_w = 0;
            miu = 0;
        end

        % control
        switch switch_control
            case 0
                [v, w] = control.controller_my(x_current, X_ref(i,1:2,k), X_i2_hat(i,:,k), t_now, l, v_cmd);
            case 1
                [v, w] = control.controller_my(x_current, X_ref(i,1:2,k), X_i2_hat(i,:,k), t_now, l, v_cmd);
            case 2
                [v, w, swcontrol_state{i}] = control.controller_swcontrol(x_current, X_ref(i,1:2,k), X_i2_hat(i,:,k), t_now, l, v_cmd, swcontrol_state{i});
            case 3
                [v, w, adaptivecontrol_state{i}] = control.controller_adaptivecontrol(x_current, X_ref(i,1:2,k), X_i2_hat(i,:,k), t_now, l, v_cmd, adaptivecontrol_state{i}, adaptivecontrol_limits);
        end
        control_history(i, :, k) = [v, w];

        % Store disturbances
        disturbance_history(i, :, k) = [eta_v, eta_w, miu];

        % Observer estimation
        % Calculate observation error
        theta = x_current(3);
        X_i1 = [x_current(1) + l*cos(theta);
                x_current(2) + l*sin(theta)];
        e_i1 = X_i1 - X_i1_hat(i, :, k)';

        % Control input mapping: b*U represents control effect on [x, y]    
        U = [v; w];
        b = [cos(theta), -l*sin(theta);
             sin(theta),  l*cos(theta)];

        % Call observer
        [X_i1_hat_new, X_i2_hat_new] = observers.D_my_observer(b, U, e_i1, ...
            X_i1_hat(i, :, k)', X_i2_hat(i, :, k)', t_now, t_now+dt, active_flag);

        % First-order low-pass filter, independent for each vehicle and axis.
        % X_i2_hat_filtered(i,:,k+1) = alpha_f * X_i2_hat_filtered(i,:,k) ...
        %     + (1-alpha_f) * X_i2_hat_new';

        % Store observer estimates
        X_i1_hat(i, :, k+1) = X_i1_hat_new';
        X_i2_hat(i, :, k+1) = X_i2_hat_new';

        % Communication: share estimated disturbance with other vehicles
        comm.record(i, t_now, x_current(1:2), X_i2_hat_new);

        % Decision-making: detect disturbance and record travel metrics
        dm.update(i, x_current(1:2), X_i2_hat_new);

        % Store disturbance xy history
        disturbance_xy_history(i, :, k) = [-cos(theta), 0, sin(theta);-sin(theta), 0, cos(theta)]*[eta_v, eta_w, miu]';

        % Integrate dynamics using ode45
        [~, X] = ode45(@(t,x) dynamic(t, x, v, w, eta_v, eta_w, miu), ...
                       [t_now, t_now+dt], x_current);

        % Store next state
        X_history(i, :, k+1) = X(end, :);

    end

    % Observations aligned to the next controller timestamp for every follower.
    obs_pos = reshape(X_history(:,1:2,k+1),num_vehicles,2).';
    obs_d = reshape(X_i2_hat(:,:,k+1),num_vehicles,2).';
    obs_heading = X_history(:,3,k+1).';
    obs_vw = reshape(control_history(:,:,k),num_vehicles,2).';

    % Update real-time plot
    if mod(k, plot_update_interval) == 0
        idx = 1:k+1;
        for i = 1:num_vehicles
            set(vehicle_plots{i}, 'XData', X_history(i, 1, k+1), ...
                                  'YData', X_history(i, 2, k+1));
            set(trajectory_plots{i}, 'XData', squeeze(X_history(i, 1, idx)), ...
                                     'YData', squeeze(X_history(i, 2, idx)));
            set(v_plots{i}, 'XData', time(idx), ...
                            'YData', squeeze(control_history(i, 1, idx)));
            set(w_plots{i}, 'XData', time(idx), ...
                            'YData', squeeze(control_history(i, 2, idx)));
        end
        set(leader_plot, 'XData', X_leader(1, k+1), 'YData', X_leader(2, k+1));
        set(leader_vx_plot, 'XData', time(idx), 'YData', leader_v_history(1, idx));
        set(leader_vy_plot, 'XData', time(idx), 'YData', leader_v_history(2, idx));
        title(ax_spatial, sprintf('Real-Time Vehicle Simulation (t = %.2f s)', time(k+1)));
        drawnow;

    end

    % Stop once the updated leader position reaches the goal tolerance.
    if norm(X_leader(:,k+1)-p_ref) <= goal_tolerance
        goal_reached = true;
        fprintf('Leader reached goal at t=%.2f s (error %.4f m).\n', ...
            time(k+1),norm(X_leader(:,k+1)-p_ref));
        break;
    end
end

% Keep only simulated samples before saving, without unused preallocated tails.
t_end_requested = t_end;
num_steps = k+1;
time = time(1:num_steps);
t_end = time(end);
X_history = X_history(:,:,1:num_steps);
X_i1_hat = X_i1_hat(:,:,1:num_steps);
X_i2_hat = X_i2_hat(:,:,1:num_steps);
X_i2_hat_filtered = X_i2_hat_filtered(:,:,1:num_steps);
X_ref = X_ref(:,:,1:num_steps);
control_history = control_history(:,:,1:num_steps);
disturbance_history = disturbance_history(:,:,1:num_steps);
disturbance_xy_history = disturbance_xy_history(:,:,1:num_steps);
X_leader = X_leader(:,1:num_steps);
leader_v_history = leader_v_history(:,1:num_steps);
leader_cbf_count = leader_cbf_count(1:k);
leader_qp_exitflag = leader_qp_exitflag(1:k);
leader_qp_fallback = leader_qp_fallback(1:k);
leader_cbf_violation = leader_cbf_violation(1:k);
leader_soft_cbf_slack = leader_soft_cbf_slack(1:k);
leader_soft_cbf_deficit = leader_soft_cbf_deficit(1:k);
leader_soft_cbf_violation = leader_soft_cbf_violation(1:k);
leader_input_violation = leader_input_violation(1:k);
leader_min_h0 = leader_min_h0(1:k);
leader_input_reference_id = leader_input_reference_id(1:k);
leader_input_reference_heading = leader_input_reference_heading(1:k);
leader_input_reference_undisturbed = leader_input_reference_undisturbed(1:k);
leader_reference_vw = leader_reference_vw(:,1:k);

fprintf('Simulation completed: %d vehicles, %.2f seconds\n', num_vehicles, t_end);
fprintf('Communication log: %d disturbance samples recorded.\n', comm.count());
fprintf('Disturbance CBF states: %d followers.\n', ...
    numel(disturbance_memory_state));
fprintf('Leader QP fallback: %d/%d steps.\n', ...
    nnz(leader_qp_fallback),numel(leader_qp_fallback));


fprintf('\nRun plot_figure to generate detailed analysis plots.\n');
switch switch_control
    case 0
        save("simulation_data_CBF_nohistory")
    case 1
        save("simulation_data_ROBUSTCBF")
    case 2
        save("simulation_data_CBF_switchcontrol")
    case 3
        save("simulation_data_CBF_adaptive")
end


%% Local helper: mound-shaped disturbance profile
function y = eta_v_mound(r)
    % eta_v_mound — Mound-shaped disturbance profile for eta_v.
    %   r : normalized distance from center (0 = center, 1 = edge)
    %   y : normalized disturbance multiplier
    %
    % From the edge inward: 0.3 -> 0 -> 1 times ref_eta_v.
    % Normalized radius: edge r=1, moat r=0.5, center r=0.
    % Cubic smoothstep gives continuous values and zero slopes at each join.

    r = min(max(r, 0), 1);
    y = zeros(size(r));

    inner = r <= 0.5;
    s_inner = r(inner) / 0.5;
    y(inner) = 1 - smoothstep(s_inner);

    outer = ~inner;
    s_outer = (r(outer) - 0.5) / 0.5;
    y(outer) = 0.3 * smoothstep(s_outer);
end

function y = eta_v_edge_to_center(r)
    % Full disturbance at center, zero disturbance at edge.
    r = min(max(r, 0), 1);
    y = 1 - r;
end

function y = smoothstep(s)
    y = 3*s.^2 - 2*s.^3;
end
