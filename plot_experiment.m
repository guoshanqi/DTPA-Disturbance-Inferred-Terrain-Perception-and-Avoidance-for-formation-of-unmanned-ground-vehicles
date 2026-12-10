function plot_experiment(bag_root, output_dir, visibility)
%PLOT_EXPERIMENT Export paper figures from the recorded ROS 2 experiments.
% Run plot_experiment from the MATLAB project (requires ROS Toolbox).
project_dir = fileparts(mfilename('fullpath'));
if nargin < 1 || isempty(bag_root)
    bag_root = fullfile(project_dir, 'rosbag_records');
end
if nargin < 2 || isempty(output_dir)
    output_dir = fullfile(project_dir, 'output', 'experiment_figures');
end
if nargin < 3
    visibility = 'on';
end
if ~isfolder(output_dir)
    mkdir(output_dir);
end

bag_names = {'cbf', 'robust_CBF', 'ref'};
start_time = 35; % Seconds from the start of each bag.
positions = cell(3, 5);
leader_velocity = cell(1, 2);
suffixes = {'cmd_vel', 'tracking_error', 'disturbance_estimate'};
dtpa = cell(4, 3);
for run = 1:numel(bag_names)
    bag = ros2bagreader(fullfile(bag_root, bag_names{run}));
    for vehicle = 1:4
        prefix = sprintf('/tb%d/', vehicle);
        positions{run, vehicle} = read_xy(bag, [prefix 'position'], start_time, ...
            @(msg) xy(msg.pose.position));
        if run == 2
            dtpa{vehicle, 1} = read_xy(bag, [prefix suffixes{1}], start_time, ...
                @(msg) [msg.linear.x, msg.angular.z]);
            for quantity = 2:3
                dtpa{vehicle, quantity} = read_xy(bag, ...
                    [prefix suffixes{quantity}], start_time, @(msg) xy(msg.vector));
            end
        end
    end
    positions{run, 5} = read_xy(bag, '/leader_position', start_time, @(msg) xy(msg.point));
    if run <= 2
        % Use world-frame position derivatives, as in plot_mat.m.
        leader = positions{run, 5};
        time_steps = diff(leader(:, 1));
        assert(all(time_steps > 0), 'Leader timestamps must increase in %s.', bag_names{run});
        midpoint_time = leader(1:end-1, 1) + time_steps/2;
        leader_velocity{run} = [midpoint_time, diff(leader(:, 2:3), 1, 1)./time_steps];
    end
end

colors = [0, 114, 178; 213, 94, 0; 0, 158, 115; 204, 121, 167]/255;
vehicle_styles = {'-', '--', '-.', ':'};
vehicle_labels = {'Vehicle 1', 'Vehicle 2', 'Vehicle 3', 'Vehicle 4'};
trajectory_colors = [0.5*colors + 0.5; 0, 0, 0];
trajectory_labels = [vehicle_labels, {'Leader'}];
samples = vertcat(positions{:});
x_range = [min(samples(:, 2)), max(samples(:, 2))];
y_range = [min(samples(:, 3)), max(samples(:, 3))];
trajectory_limits = [x_range + [-1, 1]*0.05*diff(x_range), ...
    y_range + [-1, 1]*0.05*diff(y_range)];

plot_positions(positions(1:2, :), trajectory_colors, trajectory_labels, ...
    {'DOP-CBF', 'DTPA'}, {'--', '-'}, visibility, output_dir, ...
    'exp_fig01_vehicle_positions', trajectory_limits);
plot_positions(positions(3, :), trajectory_colors, trajectory_labels, ...
    {}, {'-'}, visibility, output_dir, 'exp_fig08_ref_trajectory', trajectory_limits);

y_labels = {'$v$ (m s$^{-1}$)', '$\omega$ (rad s$^{-1}$)'; ...
    '$e_x$ (m)', '$e_y$ (m)'; ...
    '$\hat{d}_x$ (m s$^{-1}$)', '$\hat{d}_y$ (m s$^{-1}$)'};
file_stems = {'exp_fig02_dtpa_linear_velocity', 'exp_fig03_dtpa_angular_velocity'; ...
    'exp_fig04_dtpa_x_error', 'exp_fig05_dtpa_y_error'; ...
    'exp_fig06_dtpa_disturbance_x', 'exp_fig07_dtpa_disturbance_y'};
for quantity = 1:3
    for component = 1:2
        [fig, ax] = journal_axes(8.9, 6.2, visibility);
        last_time = max(cellfun(@(series) series(end, 1), dtpa(:, quantity)));
        if quantity == 2
            t = linspace(0, last_time, 1000);
            bound = 0.03 + (0.10 - 0.03)*exp(-0.1*t);
            fill(ax, [t, fliplr(t)], [bound, -fliplr(bound)], [0.93, 0.95, 0.98], ...
                'FaceAlpha', 0.65, 'EdgeColor', 'none', 'HandleVisibility', 'off');
            plot(ax, t, [bound; -bound], 'k--', 'LineWidth', 1.2, 'HandleVisibility', 'off');
            ax.Layer = 'bottom';
        end
        if quantity ~= 1 || component == 2
            yline(ax, 0, '-', 'Color', [0.25, 0.25, 0.25], ...
                'LineWidth', 0.65, 'HandleVisibility', 'off');
        end
        traces = gobjects(1, 4);
        for vehicle = 1:4
            series = dtpa{vehicle, quantity};
            traces(vehicle) = plot(ax, series(:, 1), series(:, component+1), ...
                'Color', colors(vehicle, :), 'LineStyle', vehicle_styles{vehicle}, ...
                'LineWidth', 1.15);
        end
        xlim(ax, [0, last_time]);
        xlabel(ax, 'Time (s)', 'Interpreter', 'latex');
        ylabel(ax, y_labels{quantity, component}, 'Interpreter', 'latex');
        journal_legend(ax, traces, vehicle_labels, 2);
        save_experiment_png(fig, output_dir, file_stems{quantity, component});
    end
end

leader_labels = {'$v_x$ (m s$^{-1}$)', '$v_y$ (m s$^{-1}$)'};
leader_files = {'exp_fig09_leader_velocity_x', 'exp_fig10_leader_velocity_y'};
leader_styles = {'--', '-'};
leader_widths = [1.0, 1.55];
last_time = max(cellfun(@(series) series(end, 1), positions(1:2, 5)));
for component = 1:2
    [fig, ax] = journal_axes(8.9, 6.2, visibility);
    ax.SortMethod = 'childorder';
    traces = gobjects(1, 2);
    for run = 1:2
        series = leader_velocity{run};
        traces(run) = plot(ax, series(:, 1), series(:, component+1), ...
            'Color', colors(run, :), 'LineStyle', leader_styles{run}, ...
            'LineWidth', leader_widths(run));
    end
    xlim(ax, [0, last_time]);
    xlabel(ax, 'Time (s)', 'Interpreter', 'latex');
    ylabel(ax, leader_labels{component}, 'Interpreter', 'latex');
    journal_legend(ax, traces, {'DOP-CBF', 'DTPA'}, 2);
    save_experiment_png(fig, output_dir, leader_files{component});
end
end

function series = read_xy(bag, topic, start_time, extract)
selection = select(bag, 'Topic', topic);
assert(selection.NumMessages > 0, 'No messages found on %s.', topic);
timestamps = selection.MessageList.Time - bag.StartTime;
rows = find(timestamps >= start_time);
assert(numel(rows) >= 2, 'Fewer than two messages on %s at or after %.1f s.', ...
    topic, start_time);
messages = readMessages(selection, rows);
timestamps = timestamps(rows) - start_time;
values = cellfun(extract, messages(:), 'UniformOutput', false);
series = sortrows([timestamps(:), vertcat(values{:})], 1);
end

function values = xy(vector)
values = [vector.x, vector.y];
end

function plot_positions(positions, colors, labels, methods, styles, visibility, ...
    output_dir, file_stem, trajectory_limits)
[fig, ax] = journal_axes(16.4, 8.4, visibility);
ax.SortMethod = 'childorder';
% Approximate the photographed sand footprint in a 0.5 m square.
sand_outline = [0.00 0.77; 0.04 0.87; 0.11 0.91; 0.12 0.98; ...
    0.29 1.00; 0.38 0.94; 0.52 0.88; 0.65 0.82; 0.75 0.73; ...
    0.82 0.62; 0.88 0.49; 0.97 0.37; 1.00 0.26; 0.89 0.22; ...
    0.86 0.10; 0.74 0.06; 0.67 0.00; 0.52 0.03; 0.42 0.08; ...
    0.31 0.06; 0.21 0.12; 0.16 0.20; 0.08 0.25; 0.06 0.34; ...
    0.14 0.39; 0.20 0.37; 0.24 0.47; 0.35 0.53; 0.40 0.64; ...
    0.29 0.60; 0.22 0.66; 0.12 0.63; 0.07 0.70];
% Rotate about the original bounding-box center, then translate.
terrain_center = [0.4, 0.4];
terrain_angle = 45; % Degrees anticlockwise from the original outline.
rotation = [cosd(terrain_angle), sind(terrain_angle); ...
    -sind(terrain_angle), cosd(terrain_angle)];
sand_xy = 0.5*(sand_outline - 0.5)*rotation + terrain_center;
patch(ax, sand_xy(:, 1), sand_xy(:, 2), ...
    [0.93, 0.82, 0.66], 'EdgeColor', [0.78, 0.62, 0.42], 'LineWidth', 0.6);
traces = gobjects(1, numel(labels));
for run = 1:size(positions, 1)
    for track = 1:numel(labels)
        series = positions{run, track};
        traces(track) = plot(ax, series(:, 2), series(:, 3), styles{run}, ...
            'Color', colors(track, :), 'LineWidth', 0.95 + 0.3*run);
    end
end
for method = 1:numel(methods)
    traces(end+1) = plot(ax, NaN, NaN, styles{method}, ...
        'Color', [0.35, 0.35, 0.35], 'LineWidth', 1.25);
end
xlabel(ax, '$x$ position (m)', 'Interpreter', 'latex');
ylabel(ax, '$y$ position (m)', 'Interpreter', 'latex');
axis(ax, 'equal');
axis(ax, trajectory_limits);
if ~isempty(methods)
    key = journal_legend(ax, traces, [labels, methods], 4);
    key.Location = 'southoutside';
    drawnow;
    key.Units = 'normalized';
    key.Position(1) = (1 - key.Position(3))/2;
    key.Position(2) = 0.025;
end
ax.Units = 'normalized';
ax.Position = [0.13, 0.31, 0.775, 0.64];
exportgraphics(fig, fullfile(output_dir, [file_stem, '.png']), 'Resolution', 600, 'Padding', 'figure');
end

function save_experiment_png(fig, output_dir, file_stem)
exportgraphics(fig, fullfile(output_dir, [file_stem, '.png']), 'Resolution', 600);
end

function [fig, ax] = journal_axes(width, height, visibility)
fig = figure('Color', 'w', 'Visible', visibility, ...
    'Units', 'centimeters', 'Position', [2, 2, width, height]);
ax = axes(fig);
hold(ax, 'on');
apply_journal_style(ax, 12);
ax.LabelFontSizeMultiplier = 1;
end

function key = journal_legend(ax, handles, labels, columns)
key = legend(ax, handles, labels, 'Location', 'northoutside', ...
    'Orientation', 'horizontal', 'NumColumns', columns, 'Box', 'off', ...
    'FontName', 'Times New Roman', 'FontSize', ax.FontSize);
end
