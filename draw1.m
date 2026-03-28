function draw()
% ==========================================
% 四旋翼无人机三维轨迹绘制（带悬停点检测）
% 自动从工作区读取 out.drone_pos
% ==========================================

% ==========================
% 读取数据
% ==========================
if evalin('base','exist(''out'',''var'')') ~= 1
    error('工作区中未找到变量 out，请先运行 Simulink 仿真');
end

out = evalin('base','out');
pos = out.drone_pos;

t = pos.time;
data = pos.signals.values;

x = data(:,1);
y = data(:,2);
z = data(:,3);

dt = mean(diff(t));

% ==========================
% 悬停点检测参数（你可以调）
% ==========================
v_thresh = 0.1;    % m/s，速度阈值
min_time = 2.0;    % s，最短悬停持续时间

min_samples = round(min_time / dt);

% ==========================
% 计算速度模长
% ==========================
dx = diff(x);
dy = diff(y);
dz = diff(z);

v = sqrt(dx.^2 + dy.^2 + dz.^2) / dt;

% ==========================
% 检测悬停区间
% ==========================
hover_idx = v < v_thresh;

hover_points = [];

i = 1;
while i <= length(hover_idx)
    if hover_idx(i)
        start_i = i;
        while i <= length(hover_idx) && hover_idx(i)
            i = i + 1;
        end
        end_i = i - 1;

        if (end_i - start_i + 1) >= min_samples
            mid_i = round((start_i + end_i) / 2);
            hover_points(end+1) = mid_i; %#ok<AGROW>
        end
    else
        i = i + 1;
    end
end

% ==========================
% 三维轨迹图
% ==========================
figure('Name','四旋翼无人机三维轨迹图','NumberTitle','off');

plot3(x, y, z, 'b-', 'LineWidth', 2);
hold on;

% 起点和终点
plot3(x(1), y(1), z(1), 'go', ...
    'MarkerFaceColor','g', 'MarkerSize', 8);
plot3(x(end), y(end), z(end), 'ro', ...
    'MarkerFaceColor','r', 'MarkerSize', 8);

% 悬停点标记
if ~isempty(hover_points)
    plot3(x(hover_points), ...
          y(hover_points), ...
          z(hover_points), ...
          'md', 'MarkerFaceColor','m', ...
          'MarkerSize', 9);
end

grid on;
axis equal;

xlabel('X / m');
ylabel('Y / m');
zlabel('Z / m');
title('四旋翼无人机三维轨迹图');

% 图例
if isempty(hover_points)
    legend('飞行轨迹', '起点', '终点', ...
           'Location', 'best');
else
    legend('飞行轨迹', '起点', '终点', ...
           '悬停点', 'Location', 'best');
end

view(45, 30);
hold off;

% ==========================
% 高度-时间曲线
% ==========================
figure('Name','UAV Altitude Response','NumberTitle','off');
plot(t, z, 'k-', 'LineWidth', 2);
grid on;

xlabel('Time / s');
ylabel('Z / m');
title('Quadrotor UAV Altitude vs Time');
legend('Altitude Response', 'Location', 'best');

% ==========================
% 控制台输出悬停信息
% ==========================
fprintf('检测到 %d 个悬停点:\n', length(hover_points));
for k = 1:length(hover_points)
    idx = hover_points(k);
    fprintf('  悬停点 %d: t = %.2f s, 位置 = [%.2f, %.2f, %.2f] m\n', ...
        k, t(idx), x(idx), y(idx), z(idx));
end

end
