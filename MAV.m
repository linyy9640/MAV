clear; clc; close all;
%%
pa=mavParams();
x0=zeros(12,1);%12个状态量：Pn,Pe,Pd,u,v,w,phi,th,psi,p,q,r
x0(4)=0.01;

%% 求解微分方程
Tspan=0:0.05:60;
opts=odeset('RelTol',1e-5,'AbsTol',1e-6);
[t,x]=ode45(@(t,x)MAV_ode(t,x,pa,PD(x)),Tspan,x0,opts);

%% ======== 数据可视化与表格输出 ========
% 计算需要的派生数据
Va_data = sqrt(x(:,4).^2 + x(:,5).^2 + x(:,6).^2); % 空速
Alt_data = -x(:,3); % 高度 (NED中Z向下为正，所以取负)

% 1. 绘制飞行轨迹 (2D平面图：看盘旋轨迹)
figure('Name', '飞行轨迹', 'Position', [100 100 600 500]);
plot(x(:,2), x(:,1), 'b-', 'LineWidth', 1.5); % X轴是东(Pe)，Y轴是北(Pn)
hold on;
plot(x(1,2), x(1,1), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g'); % 起点
plot(x(end,2), x(end,1), 'rs', 'MarkerSize', 8, 'MarkerFaceColor', 'r'); % 终点
grid on; axis equal;
xlabel('East (m)'); ylabel('North (m)'); title('无人机飞行轨迹 (东-北平面)');
legend('飞行轨迹', '起点', '终点');

% 2. 绘制高度与速度曲线
figure('Name', '高度与速度', 'Position', [100 100 800 400]);
subplot(1,2,1);
plot(t, Alt_data, 'b-', 'LineWidth', 1.5);
grid on; xlabel('Time (s)'); ylabel('Altitude (m)'); title('飞行高度');

subplot(1,2,2);
plot(t, Va_data, 'r-', 'LineWidth', 1.5);
grid on; xlabel('Time (s)'); ylabel('Airspeed (m/s)'); title('空速');

% 3. 绘制姿态角 (欧拉角)
figure('Name', '姿态角', 'Position', [100 100 800 400]);
plot(t, rad2deg(x(:,7)), 'r', t, rad2deg(x(:,8)), 'g', t, rad2deg(x(:,9)), 'b', 'LineWidth', 1.5);
grid on; xlabel('Time (s)'); ylabel('Angle (deg)');
legend('Roll (\phi)', 'Pitch (\theta)', 'Yaw (\psi)');
title('姿态角变化');

% 4. 生成并打印数据表
% 为了表格干净，我们不打印全部数据，而是等时间间隔提取 10 行
num_rows = 10;
idx = round(linspace(1, length(t), num_rows));

% 提取数据
Time_col = t(idx);
Alt_col = Alt_data(idx);
Airspeed_col = Va_data(idx);
Roll_col = rad2deg(x(idx,7));
Pitch_col = rad2deg(x(idx,8));
Yaw_col = rad2deg(x(idx,9));

% 创建 MATLAB Table
FlightData = table(Time_col, Alt_col, Airspeed_col, Roll_col, Pitch_col, Yaw_col, ...
    'VariableNames', {'Time_s', 'Altitude_m', 'Airspeed_mps', 'Roll_deg', 'Pitch_deg', 'Yaw_deg'});

disp('================ 飞行数据摘要 ================');
disp(FlightData);
disp('==============================================');

%% ======== 3D 动画展示 ========
figure('Name', 'MAV 三维空间飞行展示', 'Color', 'w', 'Position', [100 100 1200 800]);
h_plane = draw_aircraft(); 

% 1. 动态计算坐标轴范围
margin = 150; % 距离轨迹边缘留 150 米的空隙
min_x = min(x(:,2)) - margin;
max_x = max(x(:,2)) + margin;
min_y = min(x(:,1)) - margin;
max_y = max(x(:,1)) + margin;
max_z = max(-x(:,3)) + 50;      

axis([min_x max_x min_y max_y 0 max_z]); 
grid on; 
view(-30, 35);            
camproj('perspective');   % 开启透视
xlabel('East (X)'); ylabel('North (Y)'); zlabel('Altitude (Z)');

% 2. 绘制半透明地面
[Xg, Yg] = meshgrid(min_x:50:max_x, min_y:50:max_y);
Zg = zeros(size(Xg));
surf(Xg, Yg, Zg, 'FaceColor', [0.9 0.9 0.9], 'EdgeColor', 'none', 'FaceAlpha', 0.6);

% 3. 初始化轨迹线（红色）和 地面投影线（蓝色虚线）
h_traj = plot3(nan, nan, nan, 'r-', 'LineWidth', 2);
h_shadow = plot3(nan, nan, nan, 'b--', 'LineWidth', 1.5); 

% 4. 动画播放参数设置
scale_factor = 8;   % 飞机放大倍数
step = 2;           % 步长（越小越慢）

% 5. 开始动画循环
for i = 1:step:length(t)
    % 提取位置并转坐标系 (NED 转 ENU)
    Pn = x(i,1); Pe = x(i,2); Pd = x(i,3); 
    P_plot = [Pe, Pn, -Pd]; 
    
    % 提取姿态
    phi = x(i,7); th = x(i,8); psi = x(i,9);
    
    % 计算旋转矩阵
    cphi=cos(phi); cpsi=cos(psi); cth=cos(th); 
    sphi=sin(phi); spsi=sin(psi); sth=sin(th);
    R_ned = [cth*cpsi, sphi*sth*cpsi-cphi*spsi, cphi*sth*cpsi+sphi*spsi
             cth*spsi, sphi*sth*spsi+cphi*cpsi, cphi*sth*spsi-sphi*cpsi
             -sth,     sphi*cth,                cphi*cth];
             
    R_plot = [0 1 0; 1 0 0; 0 0 -1] * R_ned;
    M_fix = [-1 0 0; 0 1 0; 0 0 -1]; 
    R_final = R_plot * M_fix * scale_factor;
    
    % 组装变换矩阵并更新飞机姿态（包含防穿模微调）
    Z_offset = 2; 
    T = [R_final, P_plot' + [0; 0; Z_offset]; 0 0 0 1];
    
    set(h_plane, 'Matrix', T);
    
    % 更新 3D 轨迹线
    set(h_traj, 'XData', x(1:i,2), 'YData', x(1:i,1), 'ZData', -x(1:i,3));
    
    % 更新地面投影线 (Z 始终为 0)
    set(h_shadow, 'XData', x(1:i,2), 'YData', x(1:i,1), 'ZData', zeros(1, i));
    
    % 刷新画面并控制速度
    drawnow; 
    pause(0.02); 
end