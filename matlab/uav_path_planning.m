%% ============================================================
% 风环境下无人机路径规划 —— 完整仿真代码
% 基于 赵嶷飞等(2026) 方法框架
% 数据集：U3DWind 北京东华门街道
% ============================================================
clear; clc; close all;

%% ============================================================
% 1. 加载数据 & 空域建模
% ============================================================
fprintf('=== 1. 加载风场数据 ===\n');

% 请将 beijing_wind_100x100.mat 放在 matlab/ 或 output/ 目录下
% 或修改下面的路径为你的实际文件路径
data_file = '../output/beijing_wind_100x100.mat';
if ~exist(data_file, 'file')
    data_file = 'beijing_wind_100x100.mat';
end
if ~exist(data_file, 'file')
    error('找不到数据文件! 请将 beijing_wind_100x100.mat 放到 matlab/ 目录下。');
end
load(data_file);

% 选择风向场景: d00=北风, d90=东风, d180=南风
% 修改这里切换风向 ↓
WIND_DIR = 'd00';  % 可选: 'd00', 'd90', 'd180'

switch WIND_DIR
    case 'd00'
        wind_U = wind_U_d00; wind_V = wind_V_d00; TKE = TKE_d00;
        wind_label = '0° (北风)';
    case 'd90'
        wind_U = wind_U_d90; wind_V = wind_V_d90; TKE = TKE_d90;
        wind_label = '90° (东风)';
    case 'd180'
        wind_U = wind_U_d180; wind_V = wind_V_d180; TKE = TKE_d180;
        wind_label = '180° (南风)';
    otherwise
        error('未知风向: %s, 可选: d00, d90, d180', WIND_DIR);
end
fprintf('   风向: %s\n', wind_label);
fprintf('   网格: %d × %d, 分辨率: %.0f m\n', size(obstacle,1), size(obstacle,2), grid_resolution);

% ---- 空域建模 ----
rows = size(obstacle, 1);
cols = size(obstacle, 2);

% 飞行禁区综合判定
TKE_threshold = 0.15;  % 湍流动能阈值 (m²/s²)
MAX_CROSSWIND = 8.0;   % 最大抗侧风能力 (m/s)，ped数据风速低所以基本不触发
no_fly = obstacle;
no_fly(TKE > TKE_threshold) = 1;

fprintf('   建筑格子: %d (%.1f%%)\n', sum(obstacle(:)), sum(obstacle(:))/numel(obstacle)*100);
fprintf('   禁飞格子: %d (%.1f%%)\n', sum(no_fly(:)), sum(no_fly(:))/numel(no_fly)*100);

% 设定起止点（确保在同一连通区域）
fprintf('   正在分析连通区域...\n');
CC = bwconncomp(no_fly == 0, 8);  % 8连通分析
fprintf('   可飞区域分为 %d 个连通片\n', CC.NumObjects);

% 取最大连通片
[~, largest_idx] = max(cellfun(@numel, CC.PixelIdxList));
valid_cells = CC.PixelIdxList{largest_idx};
fprintf('   最大连通片包含 %d 个格点\n', length(valid_cells));

% 在最大连通片内选起止点（对角线两端）
rng(42);
[subs_r, subs_c] = ind2sub([rows, cols], valid_cells);

% 起点：左上角区域（行列号都小的）
dist_to_topleft = subs_r.^2 + subs_c.^2;
[~, sort_idx] = sort(dist_to_topleft);
start_idx = sort_idx(randi(round(length(sort_idx)*0.05)));  % 前5%
start_row = subs_r(start_idx);
start_col = subs_c(start_idx);

% 终点：右下角区域（行列号都大的）
dist_to_botright = (rows - subs_r).^2 + (cols - subs_c).^2;
[~, sort_idx] = sort(dist_to_botright);
goal_idx = sort_idx(randi(round(length(sort_idx)*0.05)));
goal_row = subs_r(goal_idx);
goal_col = subs_c(goal_idx);

fprintf('   起点: (%d, %d), 终点: (%d, %d)\n', start_col, start_row, goal_col, goal_row);

%% ============================================================
% 2. 定义代价函数 & 邻居结构
% ============================================================
fprintf('\n=== 2. 配置算法参数 ===\n');

% 代价函数权重
ALPHA_DIST = 1.0;    % 距离权重
BETA_WIND  = 0.8;    % 风能耗权重
GAMMA_TURN = 0.3;    % 拐点惩罚权重（仅 Theta* 用）

% A* 8邻域：上、下、左、右、四角
neighbor_dr = [-1, -1, -1,  0,  0,  1,  1,  1];
neighbor_dc = [-1,  0,  1, -1,  1, -1,  0,  1];
neighbor_cost = [sqrt(2), 1, sqrt(2), 1, 1, sqrt(2), 1, sqrt(2)];  % 对角=√2

fprintf('   ALPHA(距离)=%.1f, BETA(风能耗)=%.1f, GAMMA(拐点)=%.1f\n', ...
    ALPHA_DIST, BETA_WIND, GAMMA_TURN);

%% ============================================================
% 3. 标准 A*（无风，Baseline）
% ============================================================
fprintf('\n=== 3. 运行: 标准 A* (无风) ===\n');
tic;
[path_astar, cost_astar, visited_astar] = astar_planner(...
    start_row, start_col, goal_row, goal_col, ...
    rows, cols, no_fly, ...
    wind_U, wind_V, ...
    neighbor_dr, neighbor_dc, neighbor_cost, ...
    ALPHA_DIST, 0, 0);  % BETA=0, GAMMA=0 → 纯距离
time_astar = toc;
fprintf('   路径长度: %.1f m, 耗时: %.2f s, 访问节点: %d\n', ...
    cost_astar, time_astar, visited_astar);

%% ============================================================
% 4. 风感知 A*（距离 + 风能耗）
% ============================================================
fprintf('\n=== 4. 运行: 风感知 A* (距离+风能耗) ===\n');
tic;
[path_wind_astar, cost_wind_astar, visited_wind_astar] = astar_planner(...
    start_row, start_col, goal_row, goal_col, ...
    rows, cols, no_fly, ...
    wind_U, wind_V, ...
    neighbor_dr, neighbor_dc, neighbor_cost, ...
    ALPHA_DIST, BETA_WIND, 0);  % GAMMA=0 → 无拐点惩罚
time_wind_astar = toc;
fprintf('   路径代价: %.1f, 耗时: %.2f s, 访问节点: %d\n', ...
    cost_wind_astar, time_wind_astar, visited_wind_astar);

%% ============================================================
% 5. 风感知 Theta*（距离 + 风能耗 + 拐点惩罚 + 视线优化）
% ============================================================
fprintf('\n=== 5. 运行: 风感知 Theta* (距离+风能耗+拐点惩罚+视线) ===\n');
tic;
[path_theta, cost_theta, visited_theta] = theta_star_planner(...
    start_row, start_col, goal_row, goal_col, ...
    rows, cols, no_fly, ...
    wind_U, wind_V, ...
    neighbor_dr, neighbor_dc, neighbor_cost, ...
    ALPHA_DIST, BETA_WIND, GAMMA_TURN);
time_theta = toc;
fprintf('   路径代价: %.1f, 耗时: %.2f s, 访问节点: %d\n', ...
    cost_theta, time_theta, visited_theta);

%% ============================================================
% 6. 结果统计 & 对比
% ============================================================
fprintf('\n=== 6. 结果对比 ===\n');

% 计算每条路径的详细指标
stats = compute_path_stats(path_astar, path_wind_astar, path_theta, ...
    wind_U, wind_V, grid_resolution);

fprintf('              路径长度(m)  能耗代价  拐点数  计算时间(s)\n');
fprintf('  标准A*       %10.1f  %8.1f  %6d  %10.2f\n', ...
    stats.len_astar, stats.energy_astar, stats.turns_astar, time_astar);
fprintf('  风感知A*     %10.1f  %8.1f  %6d  %10.2f\n', ...
    stats.len_wind, stats.energy_wind, stats.turns_wind, time_wind_astar);
fprintf('  风感知Theta* %10.1f  %8.1f  %6d  %10.2f\n', ...
    stats.len_theta, stats.energy_theta, stats.turns_theta, time_theta);

% 相对改进（Theta* vs 标准A*）
len_improve = (stats.len_astar - stats.len_theta) / stats.len_astar * 100;
energy_improve = (stats.energy_astar - stats.energy_theta) / stats.energy_astar * 100;
turn_improve = (stats.turns_astar - stats.turns_theta) / max(stats.turns_astar, 1) * 100;
fprintf('\n   Theta* 相对标准A* 改进:\n');
fprintf('   路径长度: %.1f%%, 能耗: %.1f%%, 拐点: %.1f%%\n', ...
    len_improve, energy_improve, turn_improve);

%% ============================================================
% 7. 可视化
% ============================================================
fprintf('\n=== 7. 生成可视化 ===\n');

% ---- 图1: 算法对比 (2x2) ----
figure('Position', [50, 100, 1400, 1100]);

% (a) 建筑+禁飞区
subplot(2,2,1);
imagesc(no_fly, [0, 1]);
colormap(gca, [1 1 1; 0.85 0.85 0.85]);
hold on;
plot(start_col, start_row, 'go', 'MarkerSize', 12, 'LineWidth', 2, 'MarkerFaceColor', 'g');
plot(goal_col,  goal_row,  'r*', 'MarkerSize', 15, 'LineWidth', 2);
title('(a) No-Fly Zones & Start/Goal', 'FontWeight', 'bold', 'FontSize', 13);
legend('Start', 'Goal', 'Location', 'southwest');
axis equal tight;

% (b) 标准 A* 路径
subplot(2,2,2);
if ~isempty(path_astar)
    plot_path_on_map(no_fly, wind_speed_d00, path_astar, start_col, start_row, goal_col, goal_row);
    title(sprintf('(b) Standard A* (No Wind)\nLength=%.0fm, Turns=%d', ...
        stats.len_astar, stats.turns_astar), 'FontWeight', 'bold', 'FontSize', 13);
else
    imagesc(no_fly); title('(b) Standard A* — NO PATH FOUND', 'FontWeight', 'bold');
    axis equal tight;
end

% (c) 风感知 A* 路径
subplot(2,2,3);
if ~isempty(path_wind_astar)
    plot_path_on_map(no_fly, wind_speed_d00, path_wind_astar, start_col, start_row, goal_col, goal_row);
    title(sprintf('(c) Wind-Aware A*\nLength=%.0fm, Energy=%.0f, Turns=%d', ...
        stats.len_wind, stats.energy_wind, stats.turns_wind), 'FontWeight', 'bold', 'FontSize', 13);
else
    imagesc(no_fly); title('(c) Wind-Aware A* — NO PATH FOUND', 'FontWeight', 'bold');
    axis equal tight;
end

% (d) 风感知 Theta* 路径
subplot(2,2,4);
if ~isempty(path_theta)
    plot_path_on_map(no_fly, wind_speed_d00, path_theta, start_col, start_row, goal_col, goal_row);
    title(sprintf('(d) Wind-Aware Theta*\nLength=%.0fm, Energy=%.0f, Turns=%d', ...
        stats.len_theta, stats.energy_theta, stats.turns_theta), 'FontWeight', 'bold', 'FontSize', 13);
else
    imagesc(no_fly); title('(d) Wind-Aware Theta* — NO PATH FOUND', 'FontWeight', 'bold');
    axis equal tight;
end

sgtitle('Beijing Donghuamen — UAV Path Planning Under Wind (Dir=0°, North)', ...
    'FontSize', 16, 'FontWeight', 'bold');

% ---- 图2: 三条路径叠加对比 ----
figure('Position', [100, 150, 900, 800]);
imagesc(wind_speed_d00);
colormap(gca, jet);
hold on;
[obs_row, obs_col] = find(obstacle);
scatter(obs_col, obs_row, 15, [0.2 0.2 0.2], 'filled', 'MarkerFaceAlpha', 0.3);

h_list = [];
leg_list = {};

if ~isempty(path_astar)
    h_list(end+1) = plot(path_astar(:,2), path_astar(:,1), 'b-', 'LineWidth', 2);
    leg_list{end+1} = sprintf('Standard A* (%.0fm)', stats.len_astar);
end
if ~isempty(path_wind_astar)
    h_list(end+1) = plot(path_wind_astar(:,2), path_wind_astar(:,1), 'm-', 'LineWidth', 2);
    leg_list{end+1} = sprintf('Wind-Aware A* (%.0fm)', stats.len_wind);
end
if ~isempty(path_theta)
    h_list(end+1) = plot(path_theta(:,2), path_theta(:,1), 'r-', 'LineWidth', 2.5);
    leg_list{end+1} = sprintf('Wind-Aware Theta* (%.0fm)', stats.len_theta);
end

plot(start_col, start_row, 'go', 'MarkerSize', 14, 'LineWidth', 2, 'MarkerFaceColor', 'g');
plot(goal_col,  goal_row,  'r*', 'MarkerSize', 18, 'LineWidth', 2);

if ~isempty(h_list)
    legend(h_list, leg_list, 'Location', 'southwest', 'FontSize', 11);
end
title('Path Comparison — Beijing Donghuamen (North Wind 0°)', ...
    'FontWeight', 'bold', 'FontSize', 14);
colorbar;
axis equal tight;

% ---- 图3: 指标柱状图 ----
figure('Position', [150, 200, 1000, 400]);

subplot(1,4,1);
bar_data = [stats.len_astar, stats.len_wind, stats.len_theta];
bar(bar_data, 'FaceColor', [0.3 0.6 0.9]);
set(gca, 'XTickLabel', {'Standard A*', 'Wind A*', 'Wind Theta*'});
ylabel('Path Length (m)'); title('Path Length', 'FontWeight', 'bold');
grid on;

subplot(1,4,2);
bar_data = [stats.energy_astar, stats.energy_wind, stats.energy_theta];
bar(bar_data, 'FaceColor', [0.9 0.4 0.3]);
set(gca, 'XTickLabel', {'Standard A*', 'Wind A*', 'Wind Theta*'});
ylabel('Energy Cost'); title('Energy Cost', 'FontWeight', 'bold');
grid on;

subplot(1,4,3);
bar_data = [stats.turns_astar, stats.turns_wind, stats.turns_theta];
bar(bar_data, 'FaceColor', [0.3 0.8 0.5]);
set(gca, 'XTickLabel', {'Standard A*', 'Wind A*', 'Wind Theta*'});
ylabel('Number of Turns'); title('Path Smoothness', 'FontWeight', 'bold');
grid on;

subplot(1,4,4);
bar_data = [time_astar, time_wind_astar, time_theta];
bar(bar_data, 'FaceColor', [0.7 0.5 0.8]);
set(gca, 'XTickLabel', {'Standard A*', 'Wind A*', 'Wind Theta*'});
ylabel('Time (s)'); title('Computation Time', 'FontWeight', 'bold');
grid on;

sgtitle('Performance Comparison — Beijing Donghuamen', 'FontSize', 14, 'FontWeight', 'bold');

fprintf('   图表已生成，请在 MATLAB 中查看。\n');
fprintf('\n=== 全部完成 ===\n');

%% ============================================================
%% 子函数 1: A* 路径规划器
%% ============================================================
function [path, total_cost, visited_count] = astar_planner(...
    start_r, start_c, goal_r, goal_c, ...
    rows, cols, no_fly, ...
    wind_U, wind_V, ...
    neighbor_dr, neighbor_dc, neighbor_cost, ...
    alpha, beta, gamma)
    %#ok<*NASGU>
    grid_resolution = 20.0;  % 分辨率 (m)，与输入数据一致

    % 初始化
    g_cost = Inf(rows, cols);
    g_cost(start_r, start_c) = 0;

    f_cost = Inf(rows, cols);
    f_cost(start_r, start_c) = heuristic(start_r, start_c, goal_r, goal_c);

    parent_r = zeros(rows, cols);
    parent_c = zeros(rows, cols);

    open_set = false(rows, cols);
    open_set(start_r, start_c) = true;
    closed_set = false(rows, cols);

    visited_count = 0;

    while any(open_set(:))
        % 找 f 值最小的节点
        [~, idx] = min(f_cost(open_set));
        open_nodes = find(open_set);
        current = open_nodes(idx);
        [cur_r, cur_c] = ind2sub([rows, cols], current);

        % 到达目标
        if cur_r == goal_r && cur_c == goal_c
            path = reconstruct_path(parent_r, parent_c, start_r, start_c, goal_r, goal_c);
            total_cost = g_cost(goal_r, goal_c);
            return;
        end

        open_set(cur_r, cur_c) = false;
        closed_set(cur_r, cur_c) = true;
        visited_count = visited_count + 1;

        % 遍历 8 邻居
        for k = 1:8
            nr = cur_r + neighbor_dr(k);
            nc = cur_c + neighbor_dc(k);

            % 边界检查
            if nr < 1 || nr > rows || nc < 1 || nc > cols
                continue;
            end
            % 禁飞区检查
            if no_fly(nr, nc) == 1
                continue;
            end
            % 已关闭
            if closed_set(nr, nc)
                continue;
            end

            % ---- 计算边代价（核心：风感知） ----
            edge_dist = neighbor_cost(k) * grid_resolution;  % 实际距离(m)

            % 风向代价：沿运动方向的顺风/逆风分量
            dx = (nc - cur_c) * grid_resolution;
            dy = (nr - cur_r) * grid_resolution;
            dist = sqrt(dx^2 + dy^2);

            if dist > 0
                edge_dir_x = dx / dist;
                edge_dir_y = dy / dist;
                avg_wind_u = (wind_U(cur_r, cur_c) + wind_U(nr, nc)) / 2;
                avg_wind_v = (wind_V(cur_r, cur_c) + wind_V(nr, nc)) / 2;
                wind_along = avg_wind_u * edge_dir_x + avg_wind_v * edge_dir_y;
                % 侧风分量
                wind_cross = abs(avg_wind_u * edge_dir_y - avg_wind_v * edge_dir_x);
            else
                wind_along = 0;
                wind_cross = 0;
            end

            % 侧风超限 → 不可通行（阈值 8.0 m/s, 行人高度数据一般不触发）
            if wind_cross > 8.0
                continue;
            end

            % 总边代价 = 距离 + 风能耗（仅逆风惩罚，顺风奖励）
            wind_cost = max(0, wind_along) * edge_dist;  % 逆风→正代价
            edge_cost = alpha * edge_dist + beta * wind_cost;

            tentative_g = g_cost(cur_r, cur_c) + edge_cost;

            if tentative_g < g_cost(nr, nc)
                g_cost(nr, nc) = tentative_g;
                f_cost(nr, nc) = tentative_g + heuristic(nr, nc, goal_r, goal_c);
                parent_r(nr, nc) = cur_r;
                parent_c(nr, nc) = cur_c;
                open_set(nr, nc) = true;
            end
        end
    end

    % 无路径
    path = [];
    total_cost = Inf;
end

%% ============================================================
%% 子函数 2: Theta* 路径规划器（视线优化 + 拐点惩罚）
%% ============================================================
function [path, total_cost, visited_count] = theta_star_planner(...
    start_r, start_c, goal_r, goal_c, ...
    rows, cols, no_fly, ...
    wind_U, wind_V, ...
    neighbor_dr, neighbor_dc, neighbor_cost, ...
    alpha, beta, gamma)

    grid_resolution = 20.0;  % 分辨率 (m)

    g_cost = Inf(rows, cols);
    g_cost(start_r, start_c) = 0;

    f_cost = Inf(rows, cols);
    f_cost(start_r, start_c) = heuristic(start_r, start_c, goal_r, goal_c);

    parent_r = zeros(rows, cols);
    parent_c = zeros(rows, cols);
    prev_dir_r = zeros(rows, cols);  % 前一步方向（用于拐点惩罚）
    prev_dir_c = zeros(rows, cols);

    open_set = false(rows, cols);
    open_set(start_r, start_c) = true;
    closed_set = false(rows, cols);

    visited_count = 0;

    while any(open_set(:))
        [~, idx] = min(f_cost(open_set));
        open_nodes = find(open_set);
        current = open_nodes(idx);
        [cur_r, cur_c] = ind2sub([rows, cols], current);

        if cur_r == goal_r && cur_c == goal_c
            path = reconstruct_path(parent_r, parent_c, start_r, start_c, goal_r, goal_c);
            total_cost = g_cost(goal_r, goal_c);
            return;
        end

        open_set(cur_r, cur_c) = false;
        closed_set(cur_r, cur_c) = true;
        visited_count = visited_count + 1;

        for k = 1:8
            nr = cur_r + neighbor_dr(k);
            nc = cur_c + neighbor_dc(k);

            if nr < 1 || nr > rows || nc < 1 || nc > cols
                continue;
            end
            if no_fly(nr, nc) == 1
                continue;
            end
            if closed_set(nr, nc)
                continue;
            end

            % ---- Theta* 核心：视线检查 ----
            % 如果当前节点有父节点，尝试直接从父节点视线连接到邻居
            pr = parent_r(cur_r, cur_c);
            pc = parent_c(cur_r, cur_c);

            if pr > 0 && pc > 0 && line_of_sight(pr, pc, nr, nc, no_fly)
                % 从祖父节点直连 → 计算整段代价
                dx_total = (nc - pc) * grid_resolution;
                dy_total = (nr - pr) * grid_resolution;
                dist_total = sqrt(dx_total^2 + dy_total^2);

                % 沿整条直线的平均风代价（采样法）
                wind_cost_total = compute_wind_cost_line(pr, pc, nr, nc, ...
                    wind_U, wind_V, grid_resolution, beta);

                % 拐点惩罚：方向变化
                if prev_dir_r(cur_r, cur_c) ~= 0 || prev_dir_c(cur_r, cur_c) ~= 0
                    old_dx = prev_dir_c(cur_r, cur_c);
                    old_dy = prev_dir_r(cur_r, cur_c);
                    new_dx = nc - pc;
                    new_dy = nr - pr;
                    turn_penalty = compute_turn_penalty(old_dx, old_dy, new_dx, new_dy, gamma);
                else
                    turn_penalty = 0;
                end

                edge_cost = alpha * dist_total + wind_cost_total + turn_penalty;
                tentative_g = g_cost(pr, pc) + edge_cost;

                if tentative_g < g_cost(nr, nc)
                    g_cost(nr, nc) = tentative_g;
                    f_cost(nr, nc) = tentative_g + heuristic(nr, nc, goal_r, goal_c);
                    parent_r(nr, nc) = pr;
                    parent_c(nr, nc) = pc;
                    prev_dir_r(nr, nc) = nr - pr;
                    prev_dir_c(nr, nc) = nc - pc;
                    open_set(nr, nc) = true;
                end
            end

            % ---- 也考虑普通邻居连接 ----
            dx = (nc - cur_c) * grid_resolution;
            dy = (nr - cur_r) * grid_resolution;
            dist = sqrt(dx^2 + dy^2);

            wind_cost = compute_wind_cost_line(cur_r, cur_c, nr, nc, ...
                wind_U, wind_V, grid_resolution, beta);

            if prev_dir_r(cur_r, cur_c) ~= 0 || prev_dir_c(cur_r, cur_c) ~= 0
                old_dx = prev_dir_c(cur_r, cur_c);
                old_dy = prev_dir_r(cur_r, cur_c);
                turn_penalty = compute_turn_penalty(old_dx, old_dy, nc-cur_c, nr-cur_r, gamma);
            else
                turn_penalty = 0;
            end

            edge_cost = alpha * dist + wind_cost + turn_penalty;
            tentative_g = g_cost(cur_r, cur_c) + edge_cost;

            if tentative_g < g_cost(nr, nc)
                g_cost(nr, nc) = tentative_g;
                f_cost(nr, nc) = tentative_g + heuristic(nr, nc, goal_r, goal_c);
                parent_r(nr, nc) = cur_r;
                parent_c(nr, nc) = cur_c;
                prev_dir_r(nr, nc) = nr - cur_r;
                prev_dir_c(nr, nc) = nc - cur_c;
                open_set(nr, nc) = true;
            end
        end
    end

    path = [];
    total_cost = Inf;
end

%% ============================================================
%% 辅助函数
%% ============================================================

function h = heuristic(r1, c1, r2, c2)
    % 欧几里得距离启发函数
    h = sqrt((r1 - r2)^2 + (c1 - c2)^2) * 20;  % ×分辨率
end

function path = reconstruct_path(parent_r, parent_c, start_r, start_c, goal_r, goal_c)
    % 回溯重建路径
    path = [goal_r, goal_c];
    cur_r = goal_r; cur_c = goal_c;
    while ~(cur_r == start_r && cur_c == start_c)
        next_r = parent_r(cur_r, cur_c);
        next_c = parent_c(cur_r, cur_c);
        if next_r == 0 && next_c == 0
            break;
        end
        path = [next_r, next_c; path];
        cur_r = next_r; cur_c = next_c;
    end
end

function los = line_of_sight(r1, c1, r2, c2, no_fly)
    % Bresenham 直线检测：检查两点之间是否有障碍物
    dr = abs(r2 - r1); dc = abs(c2 - c1);
    r = r1; c = c1;
    n = 1 + dr + dc;

    if r2 > r1, r_inc = 1; else, r_inc = -1; end
    if c2 > c1, c_inc = 1; else, c_inc = -1; end

    error = dc - dr;

    for i = 1:n
        if no_fly(r, c) == 1
            los = false;
            return;
        end
        if r == r2 && c == c2
            break;
        end
        e2 = 2 * error;
        if e2 > -dr
            error = error - dr;
            c = c + c_inc;
        end
        if e2 < dc
            error = error + dc;
            r = r + r_inc;
        end
    end
    los = true;
end

function wind_cost = compute_wind_cost_line(r1, c1, r2, c2, wind_U, wind_V, res, beta)
    % 沿线段采样计算风能耗
    dx = (c2 - c1) * res;
    dy = (r2 - r1) * res;
    dist = sqrt(dx^2 + dy^2);

    if dist < 1e-6
        wind_cost = 0;
        return;
    end

    edge_dir_x = dx / dist;
    edge_dir_y = dy / dist;

    % 取两端点平均
    avg_u = (wind_U(r1, c1) + wind_U(r2, c2)) / 2;
    avg_v = (wind_V(r1, c1) + wind_V(r2, c2)) / 2;

    wind_along = avg_u * edge_dir_x + avg_v * edge_dir_y;

    % 仅逆风成本
    wind_cost = beta * max(0, wind_along) * dist;
end

function penalty = compute_turn_penalty(old_dx, old_dy, new_dx, new_dy, gamma)
    % 计算拐点惩罚：方向变化越大，惩罚越大
    old_norm = sqrt(old_dx^2 + old_dy^2);
    new_norm = sqrt(new_dx^2 + new_dy^2);

    if old_norm < 1e-6 || new_norm < 1e-6
        penalty = 0;
        return;
    end

    cos_angle = (old_dx * new_dx + old_dy * new_dy) / (old_norm * new_norm);
    cos_angle = max(-1, min(1, cos_angle));
    angle_change = acos(cos_angle);  % 弧度

    penalty = gamma * angle_change * 20;  % ×分辨率
end

function plot_path_on_map(no_fly, wind_speed, path, start_c, start_r, goal_c, goal_r)
    % 在风场热力图上叠加路径
    imagesc(wind_speed);
    colormap(gca, jet);
    hold on;

    % 建筑标记
    [obs_r, obs_c] = find(no_fly);
    scatter(obs_c, obs_r, 8, [0.3 0.3 0.3], 'filled', 'MarkerFaceAlpha', 0.5);

    % 路径
    if ~isempty(path)
        plot(path(:,2), path(:,1), 'w-', 'LineWidth', 2.5);
        plot(path(:,2), path(:,1), 'k--', 'LineWidth', 1);
    end

    plot(start_c, start_r, 'go', 'MarkerSize', 10, 'LineWidth', 2, 'MarkerFaceColor', 'g');
    plot(goal_c,  goal_r,  'r*', 'MarkerSize', 12, 'LineWidth', 2);

    colorbar;
    axis equal tight;
end

function stats = compute_path_stats(path_astar, path_wind, path_theta, wind_U, wind_V, res)
    % 计算三条路径的详细统计

    stats = struct();

    % 路径长度
    stats.len_astar = path_length(path_astar, res);
    stats.len_wind  = path_length(path_wind, res);
    stats.len_theta = path_length(path_theta, res);

    % 能耗（沿路径积分顺风/逆风）
    stats.energy_astar = path_energy(path_astar, wind_U, wind_V, res);
    stats.energy_wind  = path_energy(path_wind,  wind_U, wind_V, res);
    stats.energy_theta = path_energy(path_theta, wind_U, wind_V, res);

    % 拐点数
    stats.turns_astar = count_turns(path_astar);
    stats.turns_wind  = count_turns(path_wind);
    stats.turns_theta = count_turns(path_theta);
end

function len = path_length(path, res)
    if isempty(path) || size(path,1) < 2
        len = 0;
        return;
    end
    len = 0;
    for i = 1:size(path,1)-1
        dr = (path(i+1,1) - path(i,1)) * res;
        dc = (path(i+1,2) - path(i,2)) * res;
        len = len + sqrt(dr^2 + dc^2);
    end
end

function energy = path_energy(path, wind_U, wind_V, res)
    if isempty(path) || size(path,1) < 2
        energy = 0;
        return;
    end
    energy = 0;
    for i = 1:size(path,1)-1
        r1 = path(i,1); c1 = path(i,2);
        r2 = path(i+1,1); c2 = path(i+1,2);

        dx = (c2 - c1) * res;
        dy = (r2 - r1) * res;
        dist = sqrt(dx^2 + dy^2);

        if dist > 0
            avg_u = (wind_U(r1,c1) + wind_U(r2,c2)) / 2;
            avg_v = (wind_V(r1,c1) + wind_V(r2,c2)) / 2;
            wind_along = avg_u * dx/dist + avg_v * dy/dist;
            energy = energy + max(0, wind_along) * dist;
        end
    end
end

function n = count_turns(path)
    if isempty(path) || size(path,1) < 3
        n = 0;
        return;
    end
    n = 0;
    for i = 2:size(path,1)-1
        d1_r = path(i,1) - path(i-1,1);
        d1_c = path(i,2) - path(i-1,2);
        d2_r = path(i+1,1) - path(i,1);
        d2_c = path(i+1,2) - path(i,2);
        % 方向变化 → 拐点
        if d1_r ~= d2_r || d1_c ~= d2_c
            n = n + 1;
        end
    end
end
