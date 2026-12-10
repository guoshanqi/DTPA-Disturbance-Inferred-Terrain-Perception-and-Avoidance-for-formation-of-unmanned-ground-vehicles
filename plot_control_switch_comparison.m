function summary = plot_control_switch_comparison(script_dir, output_dir, start_time, visibility, plot_end_time)
% Compare vehicle 3, excluding the final uninitialized control sample.
if nargin < 5
    plot_end_time = Inf;
end
files = {'simulation_data_CBF_switchcontrol.mat','simulation_data_ROBUSTCBF.mat', ...
    'simulation_data_CBF_adaptive.mat'};
labels = {'Switching control','Proposed method','Adaptive control'};
legend_labels = {'switching-PPC','Proposed method','adaptive-PPC'};
variables = {'time','control_history','eta_p_history','X_history', ...
    'X_i2_hat','leader_v_history','l','swcontrol_state'};
D = cell(1,3); T = cell(1,3); U = cell(1,3); S = cell(1,3);
replay_error=NaN;
for j=1:3
    D{j}=load(fullfile(script_dir,files{j}),variables{:});
    n=numel(D{j}.time)-1;
    T{j}=reshape(D{j}.time(1:n),1,[]);
    U{j}=reshape(D{j}.control_history(3,:,1:n),2,n);
    assert(all(isfinite(U{j}),'all'),'Nonfinite control inputs in %s.',files{j});
    if j==3
        S{j}=nan(1,n); % Adaptive controller has no binary switching mode.
        continue;
    end
    robot_count=size(D{j}.control_history,1);
    log=D{j}.eta_p_history;
    assert(size(log,1)==robot_count*n,'Incomplete controller log in %s.',files{j});
    log=log(3:robot_count:end,:);
    assert(max(abs(log(:,1)'-T{j}))<1e-8,'Controller timestamps do not match.');
    if j==2
        S{j}=log(:,6)';
        assert(all(ismember(S{j},[0,1])),'Proposed switch index must be binary.');
    elseif all(ismember(log(:,6),[0,1]))
        % New simulations save the actual post-update Safety mode directly.
        S{j}=log(:,6)';
        replay_error=NaN;
    else
        error('plot_control_switch_comparison:MissingModeHistory', ...
            ['Switching-control data do not contain actual mode history. ', ...
             'Rerun main.m and save simulation_data_CBF_switchcontrol.mat.']);
    end
end
window_start=max([start_time,cellfun(@(t)t(1),T)]);
window_end=min(cellfun(@(t)t(end),T));
assert(window_end>window_start,'No shared comparison time window.');
counts=nan(3,1); rates=counts; tv_v=counts; tv_w=counts;
for j=1:3
    keep=T{j}>=window_start & T{j}<=window_end;
    T{j}=T{j}(keep); U{j}=U{j}(:,keep); S{j}=S{j}(keep);
    if j<=2
        counts(j)=nnz(diff(S{j})~=0); % Initial mode is not a switch.
        rates(j)=counts(j)/(T{j}(end)-T{j}(1));
    end
    tv_v(j)=sum(abs(diff(U{j}(1,:))));
    tv_w(j)=sum(abs(diff(U{j}(2,:))));
end
summary=table(string(labels(:)),repmat(window_start,3,1),repmat(window_end,3,1), ...
    counts,rates,tv_v,tv_w,'VariableNames',{'Method','Start_s','End_s', ...
    'SwitchCount','SwitchRate_Hz','TotalVariation_v','TotalVariation_omega'});
plot_limits = [window_start, min(window_end, plot_end_time)];
assert(plot_limits(2) > plot_limits(1), 'No shared comparison time window to plot.');
disp(summary);
writetable(summary,fullfile(output_dir,'vehicle3_control_switch_summary.csv'));
save(fullfile(output_dir,'vehicle3_control_switch_results.mat'), ...
    'T','U','S','summary','files','labels','replay_error');
for j = 1:3
    keep = T{j} < plot_end_time;
    T{j} = T{j}(keep);
    U{j} = U{j}(:, keep);
    S{j} = S{j}(keep);
end
input_colors = [0, 114, 178; 213, 94, 0; 0, 158, 115]/255;
input_styles = {'--', '-', '-.'};
input_widths = [1.0, 1.55, 1.0];
fig = figure('Color', 'w', 'Visible', visibility, ...
    'Units', 'centimeters', 'Position', [2, 2, 17.8, 13.5]);
layout = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
names = {'$v$ (m s$^{-1}$)', '$\omega$ (rad s$^{-1}$)'};
for channel=1:2
    ax = nexttile(layout);
    hold(ax, 'on');
    ax.SortMethod = 'childorder';
    lines = gobjects(1, 3);
    for j = [1, 3, 2]
        lines(j) = plot(ax, T{j}, U{j}(channel, :), ...
            'Color', input_colors(j, :), 'LineStyle', '-', ...
            'LineWidth', input_widths(j), 'DisplayName', legend_labels{j});
    end
    ylabel(ax, names{channel}, 'Interpreter', 'latex', 'FontSize', 12);
    xlim(ax, plot_limits);
    apply_journal_style(ax, 12);
    ax.Layer = 'bottom';
    ax.XTickLabel = [];
    if channel == 1
        key = legend(ax, lines, 'Orientation', 'horizontal', 'NumColumns', 3, ...
            'Box', 'off', 'FontName', 'Times New Roman', 'FontSize', 12);
        key.Layout.Tile = 'north';
    end
end
plot_mode_index(nexttile(layout), T, S, legend_labels, input_colors, input_styles, ...
    [2.8, input_widths(2)], plot_limits);
save_journal_figure(fig, output_dir, 'fig10_vehicle3_control_comparison');

fig = figure('Color', 'w', 'Visible', visibility, ...
    'Units', 'centimeters', 'Position', [2, 2, 17.8, 6.2]);
ax = axes(fig);
switch_lines = plot_mode_index(ax, T, S, legend_labels, input_colors, input_styles, ...
    [2.8, input_widths(2)], plot_limits);
legend(ax, switch_lines, 'Location', 'northoutside', ...
    'Orientation', 'horizontal', 'NumColumns', 2, 'Box', 'off', ...
    'FontName', 'Times New Roman', 'FontSize', 12);
save_journal_figure(fig, output_dir, 'fig11_vehicle3_switch_comparison');
fprintf('Switch indices: switching control 1=Safety; proposed method 1=xi correction disabled.\n');
fprintf('Comparison counts transitions, not initial activation; saved modes are preferred, missing mode histories require a new simulation.\n');
end

function switch_lines = plot_mode_index(ax, T, S, labels, colors, styles, widths, time_limits)
hold(ax, 'on');
ax.SortMethod = 'childorder';
% Keep the blue dashes visible when both traces occupy the same mode.
switch_lines = gobjects(1, 2);
for j = 1:2
    switch_lines(j) = stairs(ax, T{j}, S{j}, ...
        'Color', colors(j, :), 'LineStyle', styles{j}, ...
        'LineWidth', widths(j), 'DisplayName', labels{j});
end
xlim(ax, time_limits);
ylim(ax, [-0.1, 1.1]);
yticks(ax, [0, 1]);
xlabel(ax, 'Time (s)', 'Interpreter', 'latex', 'FontSize', 12);
ylabel(ax, 'Mode index', 'Interpreter', 'latex', 'FontSize', 12);
apply_journal_style(ax, 12);
ax.Layer = 'bottom';
end
