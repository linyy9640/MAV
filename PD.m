function delta=PD(x)
%% 提取当前状态
u=x(4);v=x(5);w=x(6);
phi=x(7);th=x(8);
p=x(10);q=x(11);
Va=sqrt(u^2+v^2+w^2);
Pd=x(3);
%% 控制逻辑
if Pd>=-1
    if Va<25 %滑跑阶段
        delta_t=1;
        th_ref=0;
        phi_ref=0;
    elseif Va<30 %抬轮阶段
        delta_t=1;
        th_ref=10*pi/180;
        phi_ref=0;
    else %离开地球表面
        delta_t=0.8;
        th_ref=10*pi/180;
        phi_ref=0;

    end
else
    if Pd>-30
        delta_t=0.8;
        th_ref=8*pi/180;
        phi_ref=0;
    else %开始横滚
        delta_t=0.65;
        th_ref=5*pi/180;
        phi_ref=30*pi/180;
    end
end
delta_a=1.5*(phi_ref-phi)-0.8*p;
delta_e=-1.0*(th_ref-th)+0.5*q;
delta_r=0;

delta_e = max(min(delta_e, 0.35), -0.35); 
delta_a = max(min(delta_a, 0.35), -0.35);

delta=[delta_t;delta_e;delta_a;delta_r];
end

