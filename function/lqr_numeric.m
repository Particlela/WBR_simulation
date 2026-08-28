%% 数值线性化版 LQR 状态空间构造
% 目标：避免符号解析解，直接代入参数进行数值求解
% 输出：A_L_num, B_L_num, U_d_num, A_orig_num, B_u_num, B_x_num, B_offset_num

%% 1) 载入参数
run('param.m');

% 运行符号推导脚本，得到 A_orig, B_u, B_x, B_offset
run('equation.m');

p = struct();
p.g = g_val;
p.R_w = R_w_val;
p.R_l = R_l_val;
p.l_l = l_l_val;
p.l_r = l_r_val;
p.l_w_l = l_w_l_val;
p.l_w_r = l_w_r_val;
p.l_b_l = l_b_l_val;
p.l_b_r = l_b_r_val;
p.l_c = l_c_val;
p.phi_c = phi_c_val;
p.m_w = m_w_val;
p.m_l_l = m_l_l_val;
p.m_l_r = m_l_r_val;
p.m_b = m_b_val;
p.I_w = I_w_val;
p.I_l_l = I_l_l_val;
p.I_l_r = I_l_r_val;
p.I_b = I_b_val;
p.I_zz = I_zz_val;

% 几何夹角（常值）
p.phi_w_l = acos((p.l_w_l^2 + p.l_l^2 - p.l_b_l^2) / (2 * p.l_w_l * p.l_l));
p.phi_w_r = acos((p.l_w_r^2 + p.l_r^2 - p.l_b_r^2) / (2 * p.l_w_r * p.l_r));
p.phi_b_l = acos((p.l_b_l^2 + p.l_l^2 - p.l_w_l^2) / (2 * p.l_b_l * p.l_l));
p.phi_b_r = acos((p.l_b_r^2 + p.l_r^2 - p.l_w_r^2) / (2 * p.l_b_r * p.l_r));

%% 2) 线性化点
% 状态子向量 X_sub = [theta_l_l; theta_l_r; theta_b]
X0 = zeros(3,1);
U0 = zeros(4,1);
DD0 = zeros(5,1);   % ddTheta = [ddtheta_w_l; ddtheta_w_r; ddtheta_l_l; ddtheta_l_r; ddtheta_b]

%% 3) 直接由 equation.m 的解析矩阵代入参数，得到数值矩阵
sym_vars = [g, R_w, R_l, l_l, l_r, l_w_l, l_w_r, l_b_l, l_b_r, l_c, phi_c, ...
            m_w, m_l_l, m_l_r, m_b, I_w, I_l_l, I_l_r, I_b, I_zz];
num_vals = [g_val, R_w_val, R_l_val, l_l_val, l_r_val, l_w_l_val, l_w_r_val, l_b_l_val, l_b_r_val, l_c_val, phi_c_val, ...
            m_w_val, m_l_l_val, m_l_r_val, m_b_val, I_w_val, I_l_l_val, I_l_r_val, I_b_val, I_zz_val];

A_orig_num = double(vpa(subs(A_orig, sym_vars, num_vals)));
B_u_num = double(vpa(subs(B_u, sym_vars, num_vals)));
B_x_num = double(vpa(subs(B_x, sym_vars, num_vals)));
B_offset_num = double(vpa(subs(B_offset, sym_vars, num_vals)));

%% 4) 静态平衡前馈 U_d（最小二乘法代入动力学方程）
% B_u * U_d + B_offset = 0
% B_u 为 5x4 超定系统，直接最小二乘求解
% 注：偏航方程自然蕴含 T_wl_l = T_wl_r，无需额外约束
U_d_num = B_u_num \ (-B_offset_num);

%% 5) 数值方式得到 T_acc（由加速度映射对 ddTheta 求雅各比）
ddX_acc_expr = [dd_s; ddphi; ddtheta_l_l; ddtheta_l_r; ddtheta_b];
T_acc_sym = jacobian(ddX_acc_expr, ddTheta);
T_acc_eq = subs(T_acc_sym, [theta_l_l, theta_l_r, dtheta_l_l, dtheta_l_r], [0, 0, 0, 0]);
T_acc_num = double(vpa(subs(T_acc_eq, sym_vars, num_vals)));

%% 6) 组装十阶状态空间 A_L, B_L
% ddTheta = A_orig^{-1}(B_u*u + B_x*X_sub)
Ainv_Bu_num = A_orig_num \ B_u_num;
Ainv_Bx_num = A_orig_num \ B_x_num;

% X_sub = E_sub * X
E_sub = zeros(3,10);
E_sub(1,5) = 1;
E_sub(2,7) = 1;
E_sub(3,9) = 1;

A_acc_num = T_acc_num * Ainv_Bx_num * E_sub;   % 5x10
B_acc_num = T_acc_num * Ainv_Bu_num;           % 5x4

A_L_num = zeros(10,10);
B_L_num = zeros(10,4);

% 一阶积分关系
A_L_num(1,2) = 1;
A_L_num(3,4) = 1;
A_L_num(5,6) = 1;
A_L_num(7,8) = 1;
A_L_num(9,10) = 1;

% 偶数行填加速度方程
A_L_num(2,:)  = A_acc_num(1,:);
A_L_num(4,:)  = A_acc_num(2,:);
A_L_num(6,:)  = A_acc_num(3,:);
A_L_num(8,:)  = A_acc_num(4,:);
A_L_num(10,:) = A_acc_num(5,:);

B_L_num(2,:)  = B_acc_num(1,:);
B_L_num(4,:)  = B_acc_num(2,:);
B_L_num(6,:)  = B_acc_num(3,:);
B_L_num(8,:)  = B_acc_num(4,:);
B_L_num(10,:) = B_acc_num(5,:);

%% 7) 离散化（按 Ts）
sys_c = ss(A_L_num, B_L_num, eye(10), zeros(10,4));
sys_d = c2d(sys_c, Ts_val);
A_d_num = sys_d.A;
B_d_num = sys_d.B;

%% 8) 打印关键信息
disp('U_d_num =');
disp(U_d_num);

disp('A_L_num size =');
disp(size(A_L_num));

disp('B_L_num size =');
disp(size(B_L_num));
