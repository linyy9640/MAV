function h = draw_aircraft()
    % 尺寸参数
    fuse_l3 = 10;       % 机身总长
    fuse_l1 = 3;        % 机头至主翼前缘
    fuse_l2 = 5;        % 机头至主翼后缘
    fuse_w  = 1.2;      % 机身宽
    fuse_h  = 1.0;      % 机身高
    
    wing_w      = 9;    % 主翼翼展
    tail_h      = 2.5;  % 垂尾高度
    tailwing_l  = 1.5;  % 平尾弦长
    tailwing_w  = 4.0;  % 平尾翼展

    % 统一颜色
    color = [0.8 0.8 0.8];
    
    % 【核心修改】：创建一个变换组，专门用来做动画
    h = hgtransform; 
    hold on; grid on; axis equal;
    
    % 绘制机身 (所有 patch 都加上 'Parent', h)
    V_nose = [0, 0, 0];
    V_f1 = [fuse_l1,  fuse_w/2,  fuse_h/2]; 
    V_f2 = [fuse_l1, -fuse_w/2,  fuse_h/2]; 
    V_f3 = [fuse_l1, -fuse_w/2, -fuse_h/2]; 
    V_f4 = [fuse_l1,  fuse_w/2, -fuse_h/2]; 
    
    V_t1 = [fuse_l3,  fuse_w/4,  fuse_h/4]; 
    V_t2 = [fuse_l3, -fuse_w/4,  fuse_h/4]; 
    V_t3 = [fuse_l3, -fuse_w/4, -fuse_h/4]; 
    V_t4 = [fuse_l3,  fuse_w/4, -fuse_h/4]; 
    
    patch('XData', [V_f1(1) V_t1(1) V_t4(1) V_f4(1)], 'YData', [V_f1(2) V_t1(2) V_t4(2) V_f4(2)], 'ZData', [V_f1(3) V_t1(3) V_t4(3) V_f4(3)], 'FaceColor', color, 'EdgeColor', 'k', 'Parent', h);
    patch('XData', [V_f2(1) V_t2(1) V_t3(1) V_f3(1)], 'YData', [V_f2(2) V_t2(2) V_t3(2) V_f3(2)], 'ZData', [V_f2(3) V_t2(3) V_t3(3) V_f3(3)], 'FaceColor', color, 'EdgeColor', 'k', 'Parent', h);
    patch('XData', [V_f1(1) V_t1(1) V_t2(1) V_f2(1)], 'YData', [V_f1(2) V_t1(2) V_t2(2) V_f2(2)], 'ZData', [V_f1(3) V_t1(3) V_t2(3) V_f2(3)], 'FaceColor', color, 'EdgeColor', 'k', 'Parent', h);
    patch('XData', [V_f3(1) V_t3(1) V_t4(1) V_f4(1)], 'YData', [V_f3(2) V_t3(2) V_t4(2) V_f4(2)], 'ZData', [V_f3(3) V_t3(3) V_t4(3) V_f4(3)], 'FaceColor', color, 'EdgeColor', 'k', 'Parent', h);
    patch('XData', [V_nose(1) V_f1(1) V_f4(1)], 'YData', [V_nose(2) V_f1(2) V_f4(2)], 'ZData', [V_nose(3) V_f1(3) V_f4(3)], 'FaceColor', color, 'EdgeColor', 'k', 'Parent', h);
    patch('XData', [V_nose(1) V_f2(1) V_f3(1)], 'YData', [V_nose(2) V_f2(2) V_f3(2)], 'ZData', [V_nose(3) V_f2(3) V_f3(3)], 'FaceColor', color, 'EdgeColor', 'k', 'Parent', h);
    patch('XData', [V_nose(1) V_f1(1) V_f2(1)], 'YData', [V_nose(2) V_f1(2) V_f2(2)], 'ZData', [V_nose(3) V_f1(3) V_f2(3)], 'FaceColor', color, 'EdgeColor', 'k', 'Parent', h);
    patch('XData', [V_nose(1) V_f3(1) V_f4(1)], 'YData', [V_nose(2) V_f3(2) V_f4(2)], 'ZData', [V_nose(3) V_f3(3) V_f4(3)], 'FaceColor', color, 'EdgeColor', 'k', 'Parent', h);
    patch('XData', [V_t1(1) V_t2(1) V_t3(1) V_t4(1)], 'YData', [V_t1(2) V_t2(2) V_t3(2) V_t4(2)], 'ZData', [V_t1(3) V_t2(3) V_t3(3) V_t4(3)], 'FaceColor', color, 'EdgeColor', 'k', 'Parent', h);

    % 绘制主翼
    w_y = wing_w / 2;
    X_w = [fuse_l1, fuse_l2, fuse_l2, fuse_l1];
    fill3(X_w, [0, 0, w_y, w_y], [0 0 0 0], color, 'EdgeColor', 'k', 'Parent', h); 
    fill3(X_w, [0, 0, -w_y, -w_y], [0 0 0 0], color, 'EdgeColor', 'k', 'Parent', h); 

    % 绘制平尾
    t_y = tailwing_w / 2;
    T_x = [fuse_l3 - tailwing_l, fuse_l3, fuse_l3, fuse_l3 - tailwing_l];
    fill3(T_x, [0, 0, t_y, t_y], [0 0 0 0], color, 'EdgeColor', 'k', 'Parent', h);
    fill3(T_x, [0, 0, -t_y, -t_y], [0 0 0 0], color, 'EdgeColor', 'k', 'Parent', h);

    % 绘制垂尾
    V_x = [fuse_l3 - tailwing_l, fuse_l3, fuse_l3, fuse_l3 - tailwing_l/2];
    V_z = [0, 0, tail_h, tail_h];
    fill3(V_x, [0 0 0 0], V_z, color, 'EdgeColor', 'k', 'Parent', h); 

    % 渲染
    light('Position', [5, 10, 10], 'Style', 'infinite');
    lighting gouraud;
    material dull;
    
    xlabel('East (X)'); ylabel('North (Y)'); zlabel('Altitude (Z)');
end