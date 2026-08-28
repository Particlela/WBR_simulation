% ==================== LQR状态空间构造 ====================
% 控制增量输入：u = U - U_d
% 对应状态：X = [s; ds; phi; dphi; theta_l_l; dtheta_l_l; theta_l_r; dtheta_l_r; theta_b; dtheta_b]

run(equation.m);
% 1) 静态平衡前馈(最小二乘法代入动力学方程)
%    B_u * U_d + B_offset = 0
%    B_u 为 5x4 超定系统，直接最小二乘求解
%    注：偏航方程自然蕴含 T_wl_l = T_wl_r，无需额外约束
U_d = simplify((B_u.' * B_u) \ (B_u.' * (-B_offset)));

% 2) 加速度变换矩阵：ddX_acc = T_acc * ddTheta
%    ddX_acc = [ddot{s}; ddot{phi}; ddot{theta_l_l}; ddot{theta_l_r}; ddot{theta_b}]
ddX_acc_expr = [dd_s; ddphi; ddtheta_l_l; ddtheta_l_r; ddtheta_b];
T_acc_sym = simplify(jacobian(ddX_acc_expr, ddTheta));

% 在线性化平衡点(零角度、零角速度)取常值映射矩阵
T_acc = simplify(subs(T_acc_sym, [theta_l_l, theta_l_r, dtheta_l_l, dtheta_l_r], [0, 0, 0, 0]));

% 3) 二阶子系统：ddTheta = A_orig^{-1} (B_u*u + B_x*X_sub)
%    其中 X_sub = [theta_l_l; theta_l_r; theta_b]
Ainv_Bu = simplify(A_orig \ B_u);   % 5x4
Ainv_Bx = simplify(A_orig \ B_x);   % 5x3

% X_sub = E_sub * X，X为10维全状态
E_sub = sym(zeros(3,10));
E_sub(1,5) = 1;   % theta_l_l
E_sub(2,7) = 1;   % theta_l_r
E_sub(3,9) = 1;   % theta_b

% ddX_acc = A_acc * X + B_acc * u
A_acc = simplify(T_acc * Ainv_Bx * E_sub);   % 5x10
B_acc = simplify(T_acc * Ainv_Bu);           % 5x4

% 4) 十阶连续时间状态空间：dot{X} = A_L * X + B_L * u
A_L = sym(zeros(10,10));
B_L = sym(zeros(10,4));

% 一阶积分关系
A_L(1,2) = 1;    % dot(s) = ds
A_L(3,4) = 1;    % dot(phi) = dphi
A_L(5,6) = 1;    % dot(theta_l_l) = dtheta_l_l
A_L(7,8) = 1;    % dot(theta_l_r) = dtheta_l_r
A_L(9,10) = 1;   % dot(theta_b) = dtheta_b

% 偶数行对应加速度方程
A_L(2,:)  = A_acc(1,:);
A_L(4,:)  = A_acc(2,:);
A_L(6,:)  = A_acc(3,:);
A_L(8,:)  = A_acc(4,:);
A_L(10,:) = A_acc(5,:);

B_L(2,:)  = B_acc(1,:);
B_L(4,:)  = B_acc(2,:);
B_L(6,:)  = B_acc(3,:);
B_L(8,:)  = B_acc(4,:);
B_L(10,:) = B_acc(5,:);

A_L = simplify(A_L);
B_L = simplify(B_L);