%% Publication-quality figures from CBF and Robust CBF simulations
% This script mirrors plot.py for the MATLAB simulation and creates:
%   1) CBF/Robust-CBF position comparison and three Robust-CBF snapshots,
%   2) linear velocity, 3) angular velocity,
%   4) x tracking error, 5) y tracking error,
%   6) estimated x disturbance, 7) estimated y disturbance,
%   8) 3-D surfaces of the two low-friction regions.
%   9) DOBC (non-avoidance) position trajectories.
% Figures 2-8 use only the Robust CBF data (the proposed method).


clearvars;
close all;
clc;

%% USER SETTINGS
% Change these values in VS Code, then run this file.
PLOT_START_TIME_SECONDS = 0.0;
PLOT_END_TIME_SECONDS = 60.0;  % Exclusive cutoff for time-series plots
SHOW_FIGURES = true;            % false: save figures without displaying them

%% Input files: load each simulation once; all plots and metrics reuse these data.
script_dir = fileparts(mfilename('fullpath'));
source_files = {'simulation_data_CBF_nohistory.mat', ...
    'simulation_data_ROBUSTCBF.mat', 'simulation_data_nonavoidance.mat'};
formation_methods = {'DOP-CBF', 'DTPA', 'DOBC'};
cbf_data_file = fullfile(script_dir, source_files{1});
robust_data_file = fullfile(script_dir, source_files{2});
baseline_data_file = fullfile(script_dir, source_files{3});
output_dir = fullfile(script_dir, 'simulation_figin ures_compare');

common_variables = {'time', 'X_history', 'X_leader', 'X_ref', 'l'};
required_variables = {'time', 'X_history', 'X_leader', 'control_history', ...
    'X_ref', 'X_i2_hat', 'l', 'eta_p_history'};

cbf_data = load(cbf_data_file, common_variables{:});
robust_data = load(robust_data_file, required_variables{:});
baseline_data = load(baseline_data_file, common_variables{:});
source_data = {cbf_data, robust_data, baseline_data};
cbf_required_variables = common_variables;

%% Validate loaded simulation variables
for scenario_index = 1:numel(source_data)
    if ~all(isfield(source_data{scenario_index}, common_variables))
        error('plot_mat:MissingVariable', ...
            '%s requires time, X_history, X_leader, X_ref and l.', ...
            source_files{scenario_index});
    end
end
for variable_index = 1:numel(required_variables)
    variable_name = required_variables{variable_index};
    if ~isfield(robust_data, variable_name)
        error('plot_mat:MissingVariable', ...
            'Variable "%s" is missing from %s.', variable_name, robust_data_file);
    end
end
for variable_index = 1:numel(cbf_required_variables)
    variable_name = cbf_required_variables{variable_index};
    if ~isfield(cbf_data, variable_name)
        error('plot_mat:MissingVariable', ...
            'Variable "%s" is missing from %s.', variable_name, cbf_data_file);
    end
end

time = robust_data.time(:).';
cbf_time = cbf_data.time(:).';
number_of_vehicles = size(robust_data.X_history, 1);
number_of_samples = numel(time);
if number_of_vehicles ~= 4
    error('plot_mat:VehicleCount', ...
        'Expected four vehicles, but X_history contains %d.', number_of_vehicles);
end
if size(robust_data.X_history, 3) ~= number_of_samples || ...
        size(robust_data.control_history, 3) ~= number_of_samples || ...
        size(robust_data.X_ref, 3) ~= number_of_samples || ...
        size(robust_data.X_i2_hat, 3) ~= number_of_samples || ...
        size(robust_data.X_leader, 2) ~= number_of_samples
    error('plot_mat:DataSize', 'The saved arrays do not share the time-vector length.');
end
if size(cbf_data.X_history, 1) ~= number_of_vehicles || ...
        size(cbf_data.X_history, 3) ~= numel(cbf_time) || ...
        size(cbf_data.X_leader, 2) ~= numel(cbf_time)
    error('plot_mat:CBFDataSize', ...
        'The CBF position arrays are inconsistent with the CBF time vector.');
end
if PLOT_START_TIME_SECONDS < time(1) || PLOT_START_TIME_SECONDS >= time(end)
    error('plot_mat:StartTime', ...
        'PLOT_START_TIME_SECONDS must be in [%.3f, %.3f) s.', time(1), time(end));
end
if PLOT_START_TIME_SECONDS < cbf_time(1) || ...
        PLOT_START_TIME_SECONDS >= cbf_time(end)
    error('plot_mat:CBFStartTime', ...
        'PLOT_START_TIME_SECONDS must also be in the CBF range [%.3f, %.3f) s.', ...
        cbf_time(1), cbf_time(end));
end
if ~exist(output_dir, 'dir')
    mkdir(output_dir);
end

position_indices = find(time >= PLOT_START_TIME_SECONDS);
cbf_position_indices = find(cbf_time >= PLOT_START_TIME_SECONDS);
% The last control/reference entry is not updated by the simulation loop.
series_indices = find(time(1:end-1) >= PLOT_START_TIME_SECONDS & ...
    time(1:end-1) < PLOT_END_TIME_SECONDS);
if isempty(series_indices)
    error('plot_mat:PlotTimeRange', 'No samples to plot in [%g, %g) s.', ...
        PLOT_START_TIME_SECONDS, PLOT_END_TIME_SECONDS);
end
time_limits = [PLOT_START_TIME_SECONDS, ...
    min(PLOT_END_TIME_SECONDS, max(time(end), cbf_time(end)))];

%% Formation error for CBF, ROBUSTCBF and nonavoidance (from simulation start)
% Use the same controlled point as the tracking-error plots:
% p_i = [x_i + l*cos(theta_i), y_i + l*sin(theta_i)].
% e_i(k) = norm(p_i(k) - X_ref(i,1:2,k), 2), in metres.
% Report E = sum_k sum_i e_i(k)/(N*K): average over vehicles and samples.
% This statistic is independent of PLOT_START_TIME_SECONDS. The final sample
% is excluded because main.m leaves its reference entry uninitialized.
formation_start_time = 0.0;
formation_files = source_files;
formation_results = struct([]);
spacing_pair_summary = table();
for scenario_index = 1:numel(formation_files)
    scenario_file = formation_files{scenario_index};
    D = source_data{scenario_index};
    if ~all(isfield(D, {'time', 'X_history', 'X_ref', 'l'}))
        error('plot_mat:FormationVariables', ...
            '%s requires time, X_history, X_ref and l.', scenario_file);
    end
    scenario_time = D.time(:).';
    vehicle_count = size(D.X_history, 1);
    if isempty(scenario_time) || any(~isfinite(scenario_time)) || ...
            any(diff(scenario_time) <= 0) || vehicle_count < 2 || ...
            size(D.X_history, 2) < 3 || size(D.X_ref, 2) < 2 || ...
            size(D.X_ref, 1) ~= vehicle_count || ...
            size(D.X_history, 3) ~= numel(scenario_time) || ...
            size(D.X_ref, 3) ~= numel(scenario_time) || ...
            ~isscalar(D.l) || ~isfinite(D.l)
        error('plot_mat:FormationDataSize', ...
            'Invalid formation data dimensions or time vector in %s.', scenario_file);
    end
    indices = find(scenario_time >= formation_start_time & ...
        scenario_time < scenario_time(end));
    if isempty(indices)
        error('plot_mat:FormationTimeRange', ...
            'No valid reference samples at t >= %g s in %s.', ...
            formation_start_time, scenario_file);
    end
    theta = D.X_history(:, 3, indices);
    error_x = D.X_history(:, 1, indices) + D.l*cos(theta) - D.X_ref(:, 1, indices);
    error_y = D.X_history(:, 2, indices) + D.l*sin(theta) - D.X_ref(:, 2, indices);
    vehicle_errors = reshape(hypot(error_x, error_y), vehicle_count, []);
    if any(~isfinite(vehicle_errors(:)))
        error('plot_mat:FormationNonfinite', ...
            'Nonfinite formation errors in %s.', scenario_file);
    end
    formation_results(scenario_index).scenario = scenario_file;
    formation_results(scenario_index).method = formation_methods{scenario_index};
    formation_results(scenario_index).time = scenario_time(indices);
    formation_results(scenario_index).vehicle_error_m = vehicle_errors;
    formation_results(scenario_index).mean_error_history_m = mean(vehicle_errors, 1);
    formation_results(scenario_index).mean_per_vehicle_m = mean(vehicle_errors, 2);
    formation_results(scenario_index).mean_error_m = mean(vehicle_errors(:));
    formation_results(scenario_index).start_time_s = scenario_time(indices(1));
    formation_results(scenario_index).end_time_s = scenario_time(indices(end));
    formation_results(scenario_index).sample_count = numel(indices);

    % Inter-vehicle spacing uses actual vehicle positions X_history(:,1:2,:).
    % Compare all unordered pairs against their own reference separation:
    % |norm(p_i-p_j) - norm(p_ref_i-p_ref_j)|. This measures shape distortion
    % independently of a common translation or rotation of the formation.
    vehicle_pairs = nchoosek(1:vehicle_count, 2);
    pair_count = size(vehicle_pairs, 1);
    spacing_errors = zeros(pair_count, numel(indices));
    for pair_index = 1:pair_count
        i = vehicle_pairs(pair_index, 1);
        j = vehicle_pairs(pair_index, 2);
        actual_delta = D.X_history(i, 1:2, indices) - D.X_history(j, 1:2, indices);
        target_delta = D.X_ref(i, 1:2, indices) - D.X_ref(j, 1:2, indices);
        actual_distance = hypot(actual_delta(1, 1, :), actual_delta(1, 2, :));
        target_distance = hypot(target_delta(1, 1, :), target_delta(1, 2, :));
        spacing_errors(pair_index, :) = reshape(abs(actual_distance-target_distance), 1, []);
    end
    if any(~isfinite(spacing_errors(:)))
        error('plot_mat:SpacingNonfinite', 'Nonfinite spacing errors in %s.', scenario_file);
    end
    formation_results(scenario_index).vehicle_pairs = vehicle_pairs;
    formation_results(scenario_index).spacing_error_m = spacing_errors;
    formation_results(scenario_index).mean_spacing_history_m = mean(spacing_errors, 1);
    formation_results(scenario_index).mean_per_pair_m = mean(spacing_errors, 2);
    formation_results(scenario_index).mean_spacing_error_m = mean(spacing_errors(:));
    formation_results(scenario_index).max_spacing_error_m = max(spacing_errors(:));
    pair_table = table(repmat(string(scenario_file), pair_count, 1), ...
        vehicle_pairs(:, 1), vehicle_pairs(:, 2), mean(spacing_errors, 2), ...
        max(spacing_errors, [], 2), 'VariableNames', ...
        {'Scenario', 'Vehicle_i', 'Vehicle_j', 'MeanSpacingError_m', 'MaxSpacingError_m'});
    spacing_pair_summary = [spacing_pair_summary; pair_table]; %#ok<AGROW>
end
formation_error_summary = table( ...
    string({formation_results.scenario}).', ...
    [formation_results.start_time_s].', [formation_results.end_time_s].', ...
    [formation_results.sample_count].', [formation_results.mean_error_m].', ...
    'VariableNames', {'Scenario', 'StartTime_s', 'EndTime_s', ...
    'SampleCount', 'MeanFormationError_m'});
fprintf('\nFormation error from t = %g s (mean Euclidean distance; lower is better):\n', ...
    formation_start_time);
disp(formation_error_summary);
spacing_error_summary = table(string({formation_results.scenario}).', ...
    [formation_results.start_time_s].', [formation_results.end_time_s].', ...
    [formation_results.mean_spacing_error_m].', ...
    [formation_results.max_spacing_error_m].', 'VariableNames', ...
    {'Scenario', 'StartTime_s', 'EndTime_s', 'MeanSpacingError_m', 'MaxSpacingError_m'});
fprintf('\nInter-vehicle spacing error (absolute distance error; lower is better):\n');
disp(spacing_error_summary);
% Combined comparison: tracking and spacing errors for every loaded method.
% Keep source filenames in the table so baseline data can be identified.
tracking_spacing_summary = table(string({formation_results.scenario}).', ...
    [formation_results.start_time_s].', [formation_results.end_time_s].', ...
    [formation_results.sample_count].', [formation_results.mean_error_m].', ...
    [formation_results.mean_spacing_error_m].', ...
    [formation_results.max_spacing_error_m].', 'VariableNames', ...
    {'Scenario', 'StartTime_s', 'EndTime_s', 'SampleCount', ...
    'MeanTrackingError_m', 'MeanSpacingError_m', 'MaxSpacingError_m'});
tracking_spacing_summary = addvars(tracking_spacing_summary, ...
    string({formation_results.method}).', 'Before', 'Scenario', ...
    'NewVariableNames', 'Method');
fprintf('\nCombined tracking and inter-vehicle spacing comparison:\n');
disp(tracking_spacing_summary);
writetable(tracking_spacing_summary, fullfile(output_dir, 'tracking_spacing_summary.csv'));
writetable(formation_error_summary, fullfile(output_dir, 'formation_error_summary.csv'));
writetable(spacing_error_summary, fullfile(output_dir, 'spacing_error_summary.csv'));
writetable(spacing_pair_summary, fullfile(output_dir, 'spacing_pair_summary.csv'));
save(fullfile(output_dir, 'formation_error_results.mat'), ...
    'formation_start_time', 'formation_error_summary', 'formation_results', ...
    'spacing_error_summary', 'spacing_pair_summary', 'tracking_spacing_summary');

%% Data used in the seven plots
linear_velocity = squeeze(robust_data.control_history(:, 1, :));
angular_velocity = squeeze(robust_data.control_history(:, 2, :));
disturbance_x = squeeze(robust_data.X_i2_hat(:, 1, :));
disturbance_y = squeeze(robust_data.X_i2_hat(:, 2, :));

tracking_error_x = zeros(number_of_vehicles, number_of_samples);
tracking_error_y = zeros(number_of_vehicles, number_of_samples);
for vehicle = 1:number_of_vehicles
    theta = reshape(robust_data.X_history(vehicle, 3, :), 1, []);
    controlled_x = reshape(robust_data.X_history(vehicle, 1, :), 1, []) + robust_data.l*cos(theta);
    controlled_y = reshape(robust_data.X_history(vehicle, 2, :), 1, []) + robust_data.l*sin(theta);
    reference_x = reshape(robust_data.X_ref(vehicle, 1, :), 1, []);
    reference_y = reshape(robust_data.X_ref(vehicle, 2, :), 1, []);
    tracking_error_x(vehicle, :) = controlled_x - reference_x;
    tracking_error_y(vehicle, :) = controlled_y - reference_y;
end

% Okabe-Ito-inspired, colorblind-safe palette.
vehicle_colors = [0, 114, 178; 213, 94, 0; 0, 158, 115; 204, 121, 167]/255;
line_styles = {'-', '--', '-.', ':'};
vehicle_labels = {'Vehicle 1', 'Vehicle 2', 'Vehicle 3', 'Vehicle 4'};
vehicle_alpha = 0.5;
% MATLAB line objects do not provide portable alpha support. Mixing each color
% with white gives the same 50% appearance on a white journal background.
trajectory_colors = vehicle_alpha*vehicle_colors + (1-vehicle_alpha)*ones(4, 3);
visibility = matlab.lang.OnOffSwitchState(SHOW_FIGURES);

%% Figure 1: CBF/Robust-CBF positions and Robust-CBF formation snapshots
fig = figure('Color', 'w', 'Visible', visibility, ...
    'Units', 'centimeters', 'Position', [2, 2, 16.4, 9.6]);
ax = axes(fig);
hold(ax, 'on');

% Disturbance scenario defined in main.m. Saved runs may use older geometry.
friction_center1 = [3, 2.5];
friction_radius1 = 1.0;
friction_center2 = [4.5, 1.5];
friction_radius2 = 0.5;
ref_eta_v = 0.2;

% Meshgrid representation of the two low-friction regions. The first region
% uses the mound/moat profile from eta_v_mound; the second uses the radial
% edge-to-center profile from main.m.
grid_points = 120;
[mesh_x1, mesh_y1] = meshgrid( ...
    linspace(friction_center1(1)-friction_radius1, ...
             friction_center1(1)+friction_radius1, grid_points), ...
    linspace(friction_center1(2)-friction_radius1, ...
             friction_center1(2)+friction_radius1, grid_points));
radius_1 = hypot(mesh_x1-friction_center1(1), ...
                 mesh_y1-friction_center1(2));
friction_1 = nan(size(radius_1));
inside_1 = radius_1 <= friction_radius1;
friction_1(inside_1) = ref_eta_v*eta_v_mound( ...
    radius_1(inside_1)/friction_radius1);

[mesh_x2, mesh_y2] = meshgrid( ...
    linspace(friction_center2(1)-friction_radius2, ...
             friction_center2(1)+friction_radius2, grid_points), ...
    linspace(friction_center2(2)-friction_radius2, ...
             friction_center2(2)+friction_radius2, grid_points));
radius_2 = hypot(mesh_x2-friction_center2(1), ...
                 mesh_y2-friction_center2(2));
friction_2 = nan(size(radius_2));
inside_2 = radius_2 <= friction_radius2;
friction_2(inside_2) = ref_eta_v*eta_v_edge_to_center( ...
    radius_2(inside_2)/friction_radius2);

contour_levels = linspace(0, ref_eta_v, 13);
[~, friction_handle_1] = contourf(ax, mesh_x1, mesh_y1, friction_1, ...
    contour_levels, 'LineStyle', 'none', 'HandleVisibility', 'off');
set(friction_handle_1, 'FaceAlpha', 0.42);
[~, friction_handle_2] = contourf(ax, mesh_x2, mesh_y2, friction_2, ...
    contour_levels, 'LineStyle', 'none', 'HandleVisibility', 'off');
set(friction_handle_2, 'FaceAlpha', 0.42);

% A muted single-hue map keeps the field behind the trajectory data.
color_steps = linspace(0, 1, 128).';
friction_colormap = [1-0.25*color_steps, 1-0.18*color_steps, ...
                     1-0.45*color_steps];
colormap(ax, friction_colormap);
clim(ax, [0, ref_eta_v]);
circle_angle = linspace(0, 2*pi, 241);
plot(ax, friction_center1(1)+friction_radius1*cos(circle_angle), ...
    friction_center1(2)+friction_radius1*sin(circle_angle), ':', ...
    'Color', [0.55, 0.50, 0.25], 'LineWidth', 0.7, ...
    'HandleVisibility', 'off');
plot(ax, friction_center2(1)+friction_radius2*cos(circle_angle), ...
    friction_center2(2)+friction_radius2*sin(circle_angle), ':', ...
    'Color', [0.55, 0.50, 0.25], 'LineWidth', 0.7, ...
    'HandleVisibility', 'off');
text(ax, friction_center1(1), friction_center1(2), '$F_1$', ...
    'Interpreter', 'latex', 'HorizontalAlignment', 'center', ...
    'FontSize', 12, 'Color', [0.30, 0.27, 0.12], 'HandleVisibility', 'off');
text(ax, friction_center2(1), friction_center2(2), '$F_2$', ...
    'Interpreter', 'latex', 'HorizontalAlignment', 'center', ...
    'FontSize', 12, 'Color', [0.30, 0.27, 0.12], 'HandleVisibility', 'off');

% Reuse the terrain background for the standalone non-avoidance figure.
baseline_fig = figure('Color', 'w', 'Visible', visibility, ...
    'Units', 'centimeters', 'Position', fig.Position);
baseline_ax = copyobj(ax, baseline_fig);
colormap(baseline_ax, friction_colormap);
hold(baseline_ax, 'on');

% Color identifies the vehicle; line style identifies the controller.
% Draw CBF first so that the proposed Robust CBF trajectories remain visible.
for vehicle = 1:number_of_vehicles
    cbf_x = reshape(cbf_data.X_history(vehicle, 1, cbf_position_indices), 1, []);
    cbf_y = reshape(cbf_data.X_history(vehicle, 2, cbf_position_indices), 1, []);
    plot(ax, cbf_x, cbf_y, '--', ...
        'Color', trajectory_colors(vehicle, :), 'LineWidth', 0.95, ...
        'HandleVisibility', 'off');

    x = reshape(robust_data.X_history(vehicle, 1, position_indices), 1, []);
    y = reshape(robust_data.X_history(vehicle, 2, position_indices), 1, []);
    plot(ax, x, y, '-', 'Color', trajectory_colors(vehicle, :), ...
        'LineWidth', 1.25, 'HandleVisibility', 'off');
end
leader_x = robust_data.X_leader(1, position_indices);
leader_y = robust_data.X_leader(2, position_indices);
cbf_leader_x = cbf_data.X_leader(1, cbf_position_indices);
cbf_leader_y = cbf_data.X_leader(2, cbf_position_indices);
plot(ax, cbf_leader_x, cbf_leader_y, 'k--', 'LineWidth', 1.05, ...
    'HandleVisibility', 'off');
plot(ax, leader_x, leader_y, 'k-', 'LineWidth', 1.45, ...
    'HandleVisibility', 'off');

first_time = time(position_indices(1));
last_time = time(position_indices(end));
snapshot_times = [first_time, 0.5*(first_time + last_time), last_time];
snapshot_markers = {'o', 'd', 's'};
snapshot_labels = {'Start', 'Middle', 'End'};

for snapshot = 1:3
    [~, snapshot_index] = min(abs(time(position_indices) - snapshot_times(snapshot)));
    sample_index = position_indices(snapshot_index);
    formation_xy = squeeze(robust_data.X_history(:, 1:2, sample_index));
    closed_formation = [formation_xy; formation_xy(1, :)];
    plot(ax, closed_formation(:, 1), closed_formation(:, 2), '--', ...
        'Color', [0.72, 0.72, 0.72], 'LineWidth', 0.55, ...
        'HandleVisibility', 'off');

    for vehicle = 1:number_of_vehicles
        plot(ax, formation_xy(vehicle, 1), formation_xy(vehicle, 2), ...
            snapshot_markers{snapshot}, 'MarkerSize', 4.0, ...
            'MarkerFaceColor', vehicle_colors(vehicle, :), ...
            'MarkerEdgeColor', 'w', 'LineWidth', 0.4, ...
            'HandleVisibility', 'off');
    end

    leader_snapshot = robust_data.X_leader(:, sample_index);
    plot(ax, leader_snapshot(1), leader_snapshot(2), ...
        snapshot_markers{snapshot}, 'MarkerSize', 4.5, ...
        'MarkerFaceColor', 'k', 'MarkerEdgeColor', 'k', ...
        'HandleVisibility', 'off');
    text(ax, leader_snapshot(1), leader_snapshot(2), ...
        ['  ', snapshot_labels{snapshot}], 'FontName', 'Times New Roman', ...
        'FontSize', 12, 'Color', [0.2, 0.2, 0.2], ...
        'VerticalAlignment', 'bottom', 'HandleVisibility', 'off');
end

xlabel(ax, '$x$ position (m)', 'Interpreter', 'latex', 'FontSize', 12);
ylabel(ax, '$y$ position (m)', 'Interpreter', 'latex', 'FontSize', 12);
axis(ax, 'equal');
axis(ax, 'tight');
apply_journal_style(ax, 12);

% Compact two-key legend: color denotes identity and line style denotes method.
legend_handles = gobjects(1, 7);
for vehicle = 1:number_of_vehicles
    legend_handles(vehicle) = plot(ax, nan, nan, '-', ...
        'Color', trajectory_colors(vehicle, :), 'LineWidth', 1.4, ...
        'DisplayName', vehicle_labels{vehicle});
end
legend_handles(5) = plot(ax, nan, nan, 'k-', 'LineWidth', 1.45, ...
    'DisplayName', 'Leader');
legend_handles(6) = plot(ax, nan, nan, '--', 'Color', [0.35, 0.35, 0.35], ...
    'LineWidth', 1.05, 'DisplayName', formation_methods{1});
legend_handles(7) = plot(ax, nan, nan, '-', 'Color', [0.35, 0.35, 0.35], ...
    'LineWidth', 1.35, 'DisplayName', formation_methods{2});
trajectory_key = legend(ax, legend_handles, 'Location', 'southoutside', 'NumColumns', 4, ...
    'Orientation', 'horizontal', ...
    'Box', 'off', 'FontName', 'Times New Roman', 'FontSize', 12);

%% Figure 9: DOBC (non-avoidance) positions
baseline_time = baseline_data.time(:).';
baseline_position_indices = find(baseline_time >= PLOT_START_TIME_SECONDS);
if size(baseline_data.X_history, 1) ~= number_of_vehicles || ...
        size(baseline_data.X_leader, 1) < 2 || ...
        size(baseline_data.X_leader, 2) ~= numel(baseline_time)
    error('plot_mat:BaselineDataSize', ...
        'The non-avoidance position arrays are inconsistent with the vehicle count or time vector.');
end
if isempty(baseline_position_indices)
    error('plot_mat:BaselineStartTime', ...
        'No non-avoidance position samples at t >= %g s.', PLOT_START_TIME_SECONDS);
end
for vehicle = 1:number_of_vehicles
    x = reshape(baseline_data.X_history(vehicle, 1, baseline_position_indices), 1, []);
    y = reshape(baseline_data.X_history(vehicle, 2, baseline_position_indices), 1, []);
    plot(baseline_ax, x, y, '-', 'Color', trajectory_colors(vehicle, :), ...
        'LineWidth', 1.25, 'DisplayName', vehicle_labels{vehicle});
end
plot(baseline_ax, baseline_data.X_leader(1, baseline_position_indices), ...
    baseline_data.X_leader(2, baseline_position_indices), 'k-', ...
    'LineWidth', 1.45, 'DisplayName', 'Leader');
xlabel(baseline_ax, '$x$ position (m)', 'Interpreter', 'latex', 'FontSize', 12);
ylabel(baseline_ax, '$y$ position (m)', 'Interpreter', 'latex', 'FontSize', 12);
axis(baseline_ax, 'equal');
axis(baseline_ax, 'tight');
apply_journal_style(baseline_ax, 12);

% Use one spatial scale and one plot-box size for the stacked panels.
x_limits = [min(ax.XLim(1), baseline_ax.XLim(1)), max(ax.XLim(2), baseline_ax.XLim(2))];
y_limits = [min(ax.YLim(1), baseline_ax.YLim(1)), max(ax.YLim(2), baseline_ax.YLim(2))];
for panel = [ax, baseline_ax]
    xlim(panel, x_limits + [-1, 1]*0.03*diff(x_limits));
    ylim(panel, y_limits + [-1, 1]*0.06*diff(y_limits));
    panel.Units = 'normalized';
end
drawnow;
trajectory_key.Units = 'normalized';
trajectory_key.Position(1:2) = [(1 - trajectory_key.Position(3))/2, 0.025];
ax.Position = [0.12, 0.32, 0.84, 0.63];
baseline_ax.Position = [0.12, 0.22, 0.84, 0.63];
exportgraphics(fig, fullfile(output_dir, 'fig01_vehicle_positions.png'), 'Resolution', 600, 'Padding', 'figure');
exportgraphics(baseline_fig, fullfile(output_dir, 'fig09_nonavoidance_positions.png'), 'Resolution', 600, 'Padding', 'figure');

%% Figure 8: 3-D low-friction profiles
plot_friction_surfaces({mesh_x1, mesh_x2}, {mesh_y1, mesh_y2}, ...
    {friction_1, friction_2}, [friction_center1; friction_center2], ...
    [friction_radius1, friction_radius2], ref_eta_v, friction_colormap, ...
    'fig08_friction_areas_3d', visibility, output_dir);

%% Figures 2-7: follower time histories on the leader-velocity time axis
plot_time_series(time, linear_velocity, series_indices, time_limits, vehicle_colors, ...
    line_styles, vehicle_labels, '$v$ (m s$^{-1}$)', ...
    'fig02_linear_velocity', false, visibility, output_dir);

plot_time_series(time, angular_velocity, series_indices, time_limits, vehicle_colors, ...
    line_styles, vehicle_labels, '$\omega$ (rad s$^{-1}$)', ...
    'fig03_angular_velocity', true, visibility, output_dir);

% Each controller update records one row per follower: time, errors, bounds, mode.
log_data = robust_data.eta_p_history;
bound_time = time(1:end-1);
assert(size(log_data, 1) == number_of_vehicles*numel(bound_time) && size(log_data, 2) >= 5, ...
    'Incomplete prescribed-performance log.');
logged_times = reshape(log_data(:, 1), number_of_vehicles, []);
assert(all(abs(logged_times - bound_time) < 1e-8, 'all'), 'Performance-bound timestamps do not match.');
bounds = reshape(log_data(:, 4:5), number_of_vehicles, [], 2);
assert(all(isfinite(bounds) & bounds > 0, 'all') && all(abs(bounds - bounds(1,:,:)) < 1e-10, 'all'), ...
    'A shared envelope requires identical positive bounds for all followers.');
plot_time_series(time, tracking_error_x, series_indices, time_limits, vehicle_colors, ...
    line_styles, vehicle_labels, '$e_x$ (m)', ...
    'fig04_x_error', true, visibility, output_dir, bounds(1,series_indices,1));

plot_time_series(time, tracking_error_y, series_indices, time_limits, vehicle_colors, ...
    line_styles, vehicle_labels, '$e_y$ (m)', ...
    'fig05_y_error', true, visibility, output_dir, bounds(1,series_indices,2));

plot_time_series(time, disturbance_x, series_indices, time_limits, vehicle_colors, ...
    line_styles, vehicle_labels, '$\hat{d}_x$ (m s$^{-1}$)', ...
    'fig06_disturbance_x', true, visibility, output_dir);

plot_time_series(time, disturbance_y, series_indices, time_limits, vehicle_colors, ...
    line_styles, vehicle_labels, '$\hat{d}_y$ (m s$^{-1}$)', ...
    'fig07_disturbance_y', true, visibility, output_dir);

%% Figures 12-13: leader velocity
% Each position increment gives the velocity for the interval that it starts.
cbf_velocity = diff(cbf_data.X_leader(1:2, :), 1, 2)./diff(cbf_time);
leader_velocity = diff(robust_data.X_leader(1:2, :), 1, 2)./diff(time);

cbf_series_indices = find(cbf_time(1:end-1) >= PLOT_START_TIME_SECONDS & ...
    cbf_time(1:end-1) < PLOT_END_TIME_SECONDS);
cbf_plot_time = cbf_time(cbf_series_indices);
leader_colors = vehicle_colors([2, 1], :);  % DTPA orange, DOP-CBF blue.
plot_time_series(time, leader_velocity(1, :), series_indices, time_limits, ...
    leader_colors, line_styles, {'Leader'}, ...
    'Leader $v_x$ (m s$^{-1}$)', 'fig12_leader_velocity_x', ...
    true, visibility, output_dir, [], cbf_plot_time, cbf_velocity(1, cbf_series_indices));

plot_time_series(time, leader_velocity(2, :), series_indices, time_limits, ...
    leader_colors, line_styles, {'Leader'}, ...
    'Leader $v_y$ (m s$^{-1}$)', 'fig13_leader_velocity_y', ...
    true, visibility, output_dir, [], cbf_plot_time, cbf_velocity(2, cbf_series_indices));

fprintf(['Saved PNG figures in:\n%s\n', ...
    'Figure 1 compares DOP-CBF and DTPA. Figure 9 shows DOBC positions.\n'], ...
    output_dir);

%% Vehicle 3 control inputs and controller switching (common time window)
control_switch_summary = plot_control_switch_comparison(script_dir, ...
    output_dir, PLOT_START_TIME_SECONDS, visibility, PLOT_END_TIME_SECONDS);

%% Local plotting functions
function plot_time_series(time, values, indices, time_limits, colors, line_styles, ...
        labels, y_label, file_stem, show_zero_line, visibility, output_dir, ...
        bound, comparison_time, comparison_values)
    fig = figure('Color', 'w', 'Visible', visibility, ...
        'Units', 'centimeters', 'Position', [2, 2, 8.9, 6.2]);
    ax = axes(fig);
    hold(ax, 'on');
    has_bound = nargin >= 13 && ~isempty(bound);
    if has_bound
        t = time(indices);
        fill(ax, [t, fliplr(t)], [bound, -fliplr(bound)], [0.93, 0.95, 0.98], ...
            'FaceAlpha', 0.65, 'EdgeColor', 'none', 'HandleVisibility', 'off');
        plot(ax, t, [bound; -bound], 'k--', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    end
    if show_zero_line
        yline(ax, 0, '-', 'Color', [0.25, 0.25, 0.25], ...
            'LineWidth', 0.65, 'HandleVisibility', 'off');
    end
    has_comparison = nargin >= 15;
    line_handles = gobjects(1, numel(labels));
    line_width = 1.15;
    if has_comparison
        ax.SortMethod = 'childorder';
        comparison_handles = gobjects(1, numel(labels));
        for series = 1:numel(labels)
            comparison_handles(series) = plot(ax, comparison_time, comparison_values(series, :), ...
                '--', 'Color', colors(numel(labels)+series, :), 'LineWidth', 1.0, ...
                'DisplayName', ['DOP-CBF ' labels{series}]);
        end
        labels = cellfun(@(label) ['DTPA ' label], labels, 'UniformOutput', false);
        line_width = 1.55;
    end
    for series = 1:numel(labels)
        line_handles(series) = plot(ax, time(indices), values(series, indices), ...
            'Color', colors(series, :), 'LineStyle', line_styles{series}, ...
            'LineWidth', line_width, 'DisplayName', labels{series});
    end
    xlabel(ax, 'Time (s)', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax, y_label, 'Interpreter', 'latex', 'FontSize', 12);
    legend_location = 'best';
    if has_comparison
        line_handles = [comparison_handles, line_handles];
        legend_location = 'northoutside';
    end
    xlim(ax, time_limits);
    pad_y_limits(ax, 0.04);
    apply_journal_style(ax, 12);
    if has_bound
        ax.Layer = 'bottom';
    end

    legend(ax, line_handles, 'Location', legend_location, 'NumColumns', 2, ...
        'Box', 'off', 'FontName', 'Times New Roman', 'FontSize', 12);
    save_journal_figure(fig, output_dir, file_stem);
end

function pad_y_limits(ax, fraction)
    limits = ylim(ax);
    span = diff(limits);
    if span > 0
        ylim(ax, limits + fraction*span*[-1, 1]);
    end
end

function plot_friction_surfaces(mesh_x, mesh_y, friction, centers, radii, ...
        maximum_disturbance, color_map, file_stem, ...
        visibility, output_dir)
    fig = figure('Color', 'w', 'Visible', visibility, ...
        'Units', 'centimeters', 'Position', [2, 2, 18, 6.5]);
    layout = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    boundary_angle = linspace(0, 2*pi, 241);
    for region = 1:numel(radii)
        ax = nexttile(layout);
        hold(ax, 'on');
        center = centers(region,:);
        radius = radii(region);
        surf(ax, mesh_x{region}, mesh_y{region}, friction{region}, friction{region}, ...
            'EdgeColor', 'none', 'FaceColor', 'interp');
        plot3(ax, center(1)+radius*cos(boundary_angle), ...
            center(2)+radius*sin(boundary_angle), ...
            zeros(size(boundary_angle)), 'k:', 'LineWidth', 0.75);

        colormap(ax, color_map);
        clim(ax, [0, maximum_disturbance]);
        xlabel(ax, '$x$ (m)', 'Interpreter', 'latex', 'FontSize', 12);
        ylabel(ax, '$y$ (m)', 'Interpreter', 'latex', 'FontSize', 12);
        zlabel(ax, '$v_{dx,i}$ (m s$^{-1}$)', 'Interpreter', 'latex', 'FontSize', 12);
        title(ax, sprintf('$F%d$', region), 'Interpreter', 'latex', 'FontSize', 12);
        xlim(ax, center(1) + 1.08*radius*[-1, 1]);
        ylim(ax, center(2) + 1.08*radius*[-1, 1]);
        zlim(ax, [0, 1.08*maximum_disturbance]);
        view(ax, 42, 28);
        apply_journal_style(ax, 12);
    end

    colorbar_handle = colorbar(ax);
    colorbar_handle.Layout.Tile = 'east';
    colorbar_handle.Label.String = '$\eta_v$ (m s$^{-1}$)';
    colorbar_handle.Label.Interpreter = 'latex';
    colorbar_handle.FontName = 'Times New Roman';
    colorbar_handle.FontSize = 12;
    colorbar_handle.Label.FontSize = 12;

    save_journal_figure(fig, output_dir, file_stem);
end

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
    % Full disturbance at the center and zero at the circular boundary.
    r = min(max(r, 0), 1);
    y = 1-r;
end

function y = smoothstep(s)
    y = 3*s.^2 - 2*s.^3;
end
