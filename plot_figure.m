% Plot detailed analysis figures after simulation
% Run this after main.m completes

%% Check if simulation data exists
if ~exist('X_history', 'var')
    error('No simulation data found. Run main.m first.');
end

if ~exist('X_i1_hat', 'var')
    warning('Observer data not found. Some plots will be skipped.');
    has_observer = false;
else
    has_observer = true;
end

colors = ['r', 'b', 'g', 'm'];

%% X-Y Trajectory Plot
figure('Position', [100, 100, 700, 600]);
hold on; grid on; axis equal;
title('Vehicle Trajectories (X-Y Plane)');
xlabel('X (m)'); ylabel('Y (m)');
xlim([0, 10]); ylim([-2, 5]);

% Draw low-friction areas as contour plots
if exist('friction_center1', 'var') && exist('friction_radius1', 'var')
    cont_n = 60;  cont_levels = 12;
    [cx1, cy1] = meshgrid(linspace(friction_center1(1)-friction_radius1, friction_center1(1)+friction_radius1, cont_n), ...
                          linspace(friction_center1(2)-friction_radius1, friction_center1(2)+friction_radius1, cont_n));
    cr1 = sqrt((cx1 - friction_center1(1)).^2 + (cy1 - friction_center1(2)).^2);
    in1 = cr1 <= friction_radius1;
    cz1 = NaN(size(cx1));
    cz1(in1) = ref_eta_v * eta_v_mound(cr1(in1) / friction_radius1);
    contourf(cx1, cy1, cz1, cont_levels, 'LineColor', [0.6 0.6 0.3]);
    text(friction_center1(1), friction_center1(2), 'Low Friction 1', ...
         'HorizontalAlignment', 'center', 'FontSize', 10, 'Color', [0.5 0.5 0]);
end
if exist('friction_center2', 'var') && exist('friction_radius2', 'var')
    cont_n = 60;  cont_levels = 12;
    [cx2, cy2] = meshgrid(linspace(friction_center2(1)-friction_radius2, friction_center2(1)+friction_radius2, cont_n), ...
                          linspace(friction_center2(2)-friction_radius2, friction_center2(2)+friction_radius2, cont_n));
    cr2 = sqrt((cx2 - friction_center2(1)).^2 + (cy2 - friction_center2(2)).^2);
    in2 = cr2 <= friction_radius2;
    cz2 = NaN(size(cx2));
    cz2(in2) = ref_eta_v * eta_v_edge_to_center(cr2(in2) / friction_radius2);
    contourf(cx2, cy2, cz2, cont_levels, 'LineColor', [0.6 0.3 0.3]);
    text(friction_center2(1), friction_center2(2), 'Low Friction 2', ...
         'HorizontalAlignment', 'center', 'FontSize', 10, 'Color', [0.5 0 0]);
end

% Vehicle trajectories
for i = 1:num_vehicles
    plot(squeeze(X_history(i, 1, :)), squeeze(X_history(i, 2, :)), ...
         colors(i), 'LineWidth', 1.5, 'DisplayName', ['Vehicle ', num2str(i)]);
    % Start marker
    plot(X_history(i, 1, 1), X_history(i, 2, 1), [colors(i), 'o'], ...
         'MarkerSize', 10, 'MarkerFaceColor', colors(i));
    % End marker
    plot(X_history(i, 1, end), X_history(i, 2, end), [colors(i), 's'], ...
         'MarkerSize', 10, 'MarkerFaceColor', colors(i));
end

% Leader trajectory
if exist('X_leader', 'var')
    plot(X_leader(1, :), X_leader(2, :), 'k--', 'LineWidth', 1.5, ...
         'DisplayName', 'Leader');
end

legend('Location', 'best');

%% Position Estimation Errors
if has_observer
    figure('Position', [150, 150, 1400, 900]);

    for i = 1:num_vehicles
        subplot(2, 2, i);
        hold on; grid on;
        title(['Vehicle ', num2str(i), ' - Disturbance Estimation']);
        xlabel('Time (s)'); ylabel('Disturbance (m/s)');

        % Actual disturbance in x-y coordinates
        d_x_actual = squeeze(disturbance_xy_history(i, 1, :));
        d_y_actual = squeeze(disturbance_xy_history(i, 2, :));

        % Estimated disturbance in x-y coordinates
        d_x_est = squeeze(X_i2_hat(i, 1, :));
        d_y_est = squeeze(X_i2_hat(i, 2, :));

        plot(time, d_x_actual, 'r-', 'LineWidth', 2, 'DisplayName', 'd_x (actual)');
        plot(time, d_x_est, 'r--', 'LineWidth', 1.5, 'DisplayName', 'd_x (estimated)');
        plot(time, d_y_actual, 'b-', 'LineWidth', 2, 'DisplayName', 'd_y (actual)');
        plot(time, d_y_est, 'b--', 'LineWidth', 1.5, 'DisplayName', 'd_y (estimated)');
        legend('Location', 'best');
    end

    %% Estimated vs Real Position (4 subplots, one per vehicle)
    figure('Position', [200, 200, 1200, 900]);
    for i = 1:num_vehicles
        subplot(2, 2, i);
        hold on; grid on; axis equal;
        title(['Vehicle ', num2str(i), ' - Estimated vs Real Position']);
        xlabel('X (m)'); ylabel('Y (m)');

        x_real = squeeze(X_history(i, 1, :));
        y_real = squeeze(X_history(i, 2, :));
        x_est  = squeeze(X_i1_hat(i, 1, :));
        y_est  = squeeze(X_i1_hat(i, 2, :));

        plot(x_real, y_real, colors(i), 'LineWidth', 1.5, 'DisplayName', 'Real');
        plot(x_est,  y_est,  [colors(i), '--'], 'LineWidth', 1.5, 'DisplayName', 'Estimated');
        plot(x_real(1), y_real(1), [colors(i), 'o'], 'MarkerSize', 10, ...
             'MarkerFaceColor', colors(i));
        plot(x_real(end), y_real(end), [colors(i), 's'], 'MarkerSize', 10, ...
             'MarkerFaceColor', colors(i));
        legend('Location', 'best');
    end

    %% Position Estimation Error over Time (4 subplots)
    figure('Position', [250, 250, 1200, 900]);
    for i = 1:num_vehicles
        subplot(2, 2, i);
        hold on; grid on;
        title(['Vehicle ', num2str(i), ' - Position Estimation Error']);
        xlabel('Time (s)'); ylabel('Error (m)');

        x_real = squeeze(X_history(i, 1, :));
        y_real = squeeze(X_history(i, 2, :));
        x_est  = squeeze(X_i1_hat(i, 1, :));
        y_est  = squeeze(X_i1_hat(i, 2, :));

        e_x = x_est - x_real;
        e_y = y_est - y_real;

        plot(time, e_x, 'r-', 'LineWidth', 1.5, 'DisplayName', 'e_x');
        plot(time, e_y, 'b-', 'LineWidth', 1.5, 'DisplayName', 'e_y');
        yline(0, 'k--');
        legend('Location', 'best');
    end

    fprintf('Position and disturbance plots generated successfully.\n');
else
    fprintf('Position plots generated successfully.\n');
end

%% Local helper: mound-shaped disturbance profile
function y = eta_v_mound(r)
    % eta_v_mound — Mound-shaped disturbance profile for eta_v.
    %   r : normalized distance from center (0 = center, 1 = edge)
    %   y : normalized disturbance multiplier
    %
    % Profile: edge=0.3*ref, zero at r=0.5, peaks at ref at center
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
