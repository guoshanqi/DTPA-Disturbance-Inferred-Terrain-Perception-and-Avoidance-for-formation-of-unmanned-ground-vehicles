function plot_disturbance_live(video_file, playback_speed)
%PLOT_DISTURBANCE_LIVE Replay each method in a separate figure.
% plot_disturbance_live                    % Play DOP-CBF, then DTPA
% plot_disturbance_live("disturbance.mp4")  % Export one MP4 per method
% plot_disturbance_live("", 2)              % Play twice as fast
% Requires ROS Toolbox. Video export captures the visible figure.
arguments
    video_file (1,1) string = ""
    playback_speed (1,1) double {mustBePositive, mustBeFinite} = 1
end

project_dir = fileparts(mfilename('fullpath'));
bag_names = {'cbf', 'robust_CBF'};
method_names = {'DOP-CBF', 'DTPA'};
start_time = 35; % Bag time corresponding to video time zero.
times = cell(2, 4);
estimates = cell(2, 4);
for method = 1:2
    bag = ros2bagreader(fullfile(project_dir, 'rosbag_records', bag_names{method}));
    for robot = 1:4
        topic = sprintf('/tb%d/disturbance_estimate', robot);
        selection = select(bag, 'Topic', topic);
        elapsed = selection.MessageList.Time - bag.StartTime - start_time;
        rows = find(elapsed >= 0);
        assert(~isempty(rows), 'No messages on %s at or after %.1f s.', topic, start_time);
        messages = readMessages(selection, rows);
        [times{method, robot}, order] = sort(elapsed(rows));
        x = cellfun(@(msg) msg.vector.x, messages(:));
        y = cellfun(@(msg) msg.vector.y, messages(:));
        estimates{method, robot} = [x(order), y(order)];
    end
end

all_estimates = vertcat(estimates{:});
[folder, stem] = fileparts(video_file);
for method = 1:2
    method_file = "";
    if strlength(video_file) > 0
        method_file = fullfile(folder, stem + "_" + method_names{method} + ".mp4");
    end
    replay_method(times(method, :), estimates(method, :), all_estimates, ...
        method_names{method}, method_file, playback_speed);
end
end

function replay_method(times, estimates, all_estimates, method_name, video_file, playback_speed)
end_time = max(cellfun(@(time) time(end), times));
assert(end_time > 0, 'The selected recording has no playback duration.');
colors = [0, 114, 178; 213, 94, 0; 0, 158, 115; 204, 121, 167]/255;
styles = {'-', '--', '-.', ':'};
labels = {'Robot 1', 'Robot 2', 'Robot 3', 'Robot 4'};
components = {'$\hat{d}_x$ (m s$^{-1}$)', '$\hat{d}_y$ (m s$^{-1}$)'};
fig = figure('Color', 'w', 'Name', [method_name ' disturbance estimates'], ...
    'NumberTitle', 'off', 'Units', 'pixels', 'Position', [100, 100, 960, 540], ...
    'Resize', 'off');
layout = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(layout, method_name);
traces = gobjects(2, 4);
playhead = gobjects(2, 1);
for component = 1:2
    limits = [min([0; all_estimates(:, component)]), max([0; all_estimates(:, component)])];
    padding = max(0.05*diff(limits), 1e-3);
    ax = nexttile(layout);
    hold(ax, 'on');
    yline(ax, 0, '-', 'Color', [0.5, 0.5, 0.5]);
    for robot = 1:4
        traces(component, robot) = plot(ax, NaN, NaN, ...
            'Color', colors(robot, :), 'LineStyle', styles{robot}, 'LineWidth', 1.15);
    end
    playhead(component) = xline(ax, 0, ':', 'Color', [0.25, 0.25, 0.25]);
    ylim(ax, limits + [-padding, padding]);
    xlim(ax, [0, end_time]);
    ylabel(ax, components{component}, 'Interpreter', 'latex');
    apply_journal_style(ax);
    if component == 1
        ax.XTickLabel = [];
    else
        xlabel(ax, 'Time (s)');
    end
end
key = legend(ancestor(traces(1, 1), 'axes'), traces(1, :), ...
    labels, 'Orientation', 'horizontal', 'NumColumns', 4, 'Box', 'off');
key.Layout.Tile = 'north';

frame_rate = 30;
export_video = strlength(video_file) > 0;
if export_video
    writer = VideoWriter(char(video_file), 'MPEG-4');
    writer.FrameRate = frame_rate;
    open(writer);
    close_writer = onCleanup(@() close(writer)); %#ok<NASGU>
end

frame_count = ceil(end_time*frame_rate/playback_speed);
previous_rows = zeros(size(times));
playback_clock = tic;
for frame = 0:frame_count
    if ~export_video
        pause(max(0, frame/frame_rate - toc(playback_clock)));
    end
    if ~isgraphics(fig)
        break;
    end
    current_time = min(frame*playback_speed/frame_rate, end_time);
    for track = 1:numel(times)
        last_row = find(times{track} <= current_time, 1, 'last');
        if isempty(last_row) || last_row == previous_rows(track)
            continue;
        end
        previous_rows(track) = last_row;
        for component = 1:2
            set(traces(component, track), 'XData', times{track}(1:last_row), ...
                'YData', estimates{track}(1:last_row, component));
        end
    end
    set(playhead, 'Value', current_time);
    drawnow;
    if export_video && isgraphics(fig)
        writeVideo(writer, getframe(fig));
    end
end
end
