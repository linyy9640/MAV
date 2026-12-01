function dxdt=MAV_ode(t,x,pa,delta)
%重力加速度 
g=9.8;
%% 油门
delta_t=delta(1); %Throttle,油门,用于控制螺旋桨推力,影响空速和爬升能力
delta_e=delta(2); %Elevator,升降舵,控制机头抬头/低头
delta_a=delta(3); %Aileron,副翼,控制无人机滚转
delta_r=delta(4); %Rubber,方向舵,控制机头偏航
%% 状态量
u=x(4);v=x(5);w=x(6);
phi=x(7);th=x(8);psi=x(9);
p=x(10);q=x(11);r=x(12);
%% MAV参数
Jx=pa.Jx;Jy=pa.Jy;Jz=pa.Jz;Jxz=pa.Jxz;
th_safe=max(min(th,85*pi/180),-85*pi/180);
cphi=cos(phi);cpsi=cos(psi);cth=cos(th_safe);sphi=sin(phi);spsi=sin(psi);sth=sin(th_safe);
%% Gamma
Gamma=Jx*Jz-Jxz^2;
Gamma1 = (Jxz*(Jx-Jy+Jz))/Gamma;
Gamma2 = (Jz*(Jz-Jy)+Jxz^2)/Gamma;
Gamma3 = Jz/Gamma;
Gamma4 = Jxz/Gamma;
Gamma5 = (Jz-Jx)/Jy;
Gamma6 = Jxz/Jy;
Gamma7 = ((Jx-Jy)*Jx+Jxz^2)/Gamma;
Gamma8 = Jx/Gamma;
%% 气动力与力矩计算 
% 气动中间变量
Va=max(sqrt(u^2 + v^2 + w^2),1e-3);
if Va<0.1
    alpha=0; beta=0;
else
    alpha=atan2(w, u);
    beta=asin(v / Va);
end

% 基础升阻力系数
CL=pa.C_L_0 + pa.C_L_alpha * alpha;
CD=pa.C_D_0 + pa.C_D_alpha * alpha;

% 动压
q_bar = 0.5 * pa.rho * Va^2;

%机体系气动力系数 (CX, CY, CZ)
CX_alpha = -CD*cos(alpha) + CL*sin(alpha);
CX_q = -pa.C_D_q*cos(alpha) + pa.C_L_q*sin(alpha);
CX_de = -pa.C_D_delta_e*cos(alpha) + pa.C_L_delta_e*sin(alpha);
CX= CX_alpha+CX_q*(pa.c/(2*Va))*q+CX_de*delta_e;

CY = pa.C_Y_0 + pa.C_Y_beta*beta+ (pa.C_Y_p*p + pa.C_Y_r*r)*(pa.b/(2*Va))+ pa.C_Y_delta_a*delta_a + pa.C_Y_delta_r*delta_r;

CZ_alpha = -CD*sin(alpha)-CL*cos(alpha);
CZ_q= -pa.C_D_q*sin(alpha) - pa.C_L_q*cos(alpha);
CZ_de = -pa.C_D_delta_e*sin(alpha) - pa.C_L_delta_e*cos(alpha);
CZ = CZ_alpha + CZ_q*(pa.c/(2*Va))*q + CZ_de*delta_e;

% 合外力 (fx, fy, fz)
F_prop = 0.5 * pa.rho * pa.S_prop * pa.C_prop * ((pa.k_motor * delta_t)^2 - Va^2);

fx = -pa.m * g * sin(th) + q_bar * pa.S * CX + F_prop;
fy =  pa.m *g* cos(th) * sin(phi) + q_bar * pa.S * CY;
fz =  pa.m *g* cos(th) * cos(phi) + q_bar * pa.S * CZ;

%气动力矩 (L, M, N)
L=q_bar * pa.S * pa.b * (pa.C_l_0 + pa.C_l_beta*beta+ (pa.C_l_p*p + pa.C_l_r*r)*(pa.b/(2*Va))+ pa.C_l_delta_a*delta_a + pa.C_l_delta_r*delta_r)- pa.k_Tp * (pa.k_Omega * delta_t)^2; 

M=q_bar * pa.S * pa.c * (pa.C_m_0 + pa.C_m_alpha*alpha+ pa.C_m_q*(pa.c/(2*Va))*q + pa.C_m_delta_e*delta_e);

N=q_bar * pa.S * pa.b * (pa.C_n_0 + pa.C_n_beta*beta + (pa.C_n_p*p + pa.C_n_r*r)*(pa.b/(2*Va))+ pa.C_n_delta_a*delta_a + pa.C_n_delta_r*delta_r);
%% 旋转矩阵
R=[cth*cpsi sphi*sth*cpsi-cphi*spsi cphi*sth*cpsi+sphi*spsi
    cth*spsi sphi*sth*spsi+cphi*cpsi cphi*sth*spsi-sphi*cpsi
    -sth sphi*cth cphi*cth];
%% W矩阵
W=[1 sphi*sth/cth cphi*sth/cth
    0 cphi -sphi
    0 sphi/cth cphi/cth];
%% 运动方程组
P_d=R*[u;v;w];
Pn_d=P_d(1);Pe_d=P_d(2);Pd_d=P_d(3);
V_d=[r*v-q*w;p*w-r*u;q*u-p*v]+[fx/pa.m;fy/pa.m;fz/pa.m];
u_d=V_d(1);v_d=V_d(2);w_d=V_d(3);
TH_d=W*[p;q;r];
phi_d=TH_d(1);th_d=TH_d(2);psi_d=TH_d(3);
Omega_d=[Gamma1*p*q-Gamma2*q*r
    Gamma5*p*r-Gamma6*(p^2-r^2)
    Gamma7*p*q-Gamma1*q*r]+[Gamma3*L+Gamma4*N
    M/Jy
    Gamma4*L+Gamma8*N];
p_d=Omega_d(1);q_d=Omega_d(2);r_d=Omega_d(3);
%% 输出
dxdt=[Pn_d;Pe_d;Pd_d;u_d;v_d;w_d;phi_d;th_d;psi_d;p_d;q_d;r_d];

%地面限制
if x(3)>=0
    if dxdt(3)>0
        dxdt(3)=0;
    end
    if dxdt(6)>0
        dxdt(6)=0;
    end
end
 
end