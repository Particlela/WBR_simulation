%% 左右腿长度二维扫描下的 A_L, B_L 计算

%% 1) 载入静态参数与符号模型
run('param.m');
run('equation.m');

% 输出目录（上一级目录）
script_dir = fileparts(mfilename('fullpath'));
project_dir = fileparts(script_dir);
data_dir = fullfile(project_dir, 'data');
output_dir = fullfile(project_dir, 'output');
if ~exist(data_dir, 'dir')
	mkdir(data_dir);
end
if ~exist(output_dir, 'dir')
	mkdir(output_dir);
end

% 拟合系数文件
fit_mat_file = fullfile(data_dir, 'fit_coeff_poly3.mat');
if ~isfile(fit_mat_file)
	run('param_fit.m');
end
load(fit_mat_file, 'p_lb', 'p_lw', 'p_Ileg');

%% 2) 腿长采样范围定义
h_min = 0.11;
h_max = 0.33;
h_ls = h_min:0.01:h_max;
N = numel(h_ls);

%% 3) 固定替换变量与常量
sym_vars = [g, R_w, R_l, l_l, l_r, l_w_l, l_w_r, l_b_l, l_b_r, l_c, phi_c, ...
			m_w, m_l_l, m_l_r, m_b, I_w, I_l_l, I_l_r, I_b, I_zz];

ddX_acc_expr = [dd_s; ddphi; ddtheta_l_l; ddtheta_l_r; ddtheta_b];
T_acc_sym = jacobian(ddX_acc_expr, ddTheta);
T_acc_eq = subs(T_acc_sym, [theta_l_l, theta_l_r, dtheta_l_l, dtheta_l_r], [0, 0, 0, 0]);

E_sub = zeros(3,10);
E_sub(1,5) = 1;
E_sub(2,7) = 1;
E_sub(3,9) = 1;

%% 4) 预分配结果容器（二维腿长网格）
% 维度定义：A_L_grid(:,:,i,j) 对应 h_l = h_ls(i), h_r = h_ls(j)
A_L_grid = zeros(10,10,N,N);
B_L_grid = zeros(10,4,N,N);
A_d_grid = zeros(10,10,N,N);
B_d_grid = zeros(10,4,N,N);
U_d_grid = nan(4,N,N);
K_grid = nan(4,10,N,N);
P_grid = nan(10,10,N,N);

%% 5) 左右腿长度二重 for 循环扫描
for i = 1:N
	h_l = h_ls(i);
	for j = 1:N
		h_r = h_ls(j);

		l_w_l_k = polyval(p_lw, h_l);
		l_b_l_k = polyval(p_lb, h_l);
		I_l_l_k = polyval(p_Ileg, h_l);

		l_w_r_k = polyval(p_lw, h_r);
		l_b_r_k = polyval(p_lb, h_r);
		I_l_r_k = polyval(p_Ileg, h_r);

		num_vals = [g_val, R_w_val, R_l_val, h_l, h_r, l_w_l_k, l_w_r_k, l_b_l_k, l_b_r_k, l_c_val, phi_c_val, ...
					m_w_val, m_l_l_val, m_l_r_val, m_b_val, I_w_val, I_l_l_k, I_l_r_k, I_b_val, I_zz_val];

		A_orig_num = double(vpa(subs(A_orig, sym_vars, num_vals)));
		B_u_num = double(vpa(subs(B_u, sym_vars, num_vals)));
		B_x_num = double(vpa(subs(B_x, sym_vars, num_vals)));
		B_offset_num = double(vpa(subs(B_offset, sym_vars, num_vals)));
		T_acc_num = double(vpa(subs(T_acc_eq, sym_vars, num_vals)));

		% 静态平衡前馈 U_d（最小二乘法代入动力学方程）
		% B_u * U_d + B_offset = 0
		% B_u 为 5x4 超定系统，直接最小二乘求解
		% 注：偏航方程自然蕴含 T_wl_l = T_wl_r，无需额外约束
		U_d_k = B_u_num \ (-B_offset_num);
		U_d_grid(:,i,j) = U_d_k;

		Ainv_Bu_num = A_orig_num \ B_u_num;
		Ainv_Bx_num = A_orig_num \ B_x_num;

		A_acc_num = T_acc_num * Ainv_Bx_num * E_sub;
		B_acc_num = T_acc_num * Ainv_Bu_num;

		A_k = zeros(10,10);
		B_k = zeros(10,4);

		A_k(1,2) = 1;
		A_k(3,4) = 1;
		A_k(5,6) = 1;
		A_k(7,8) = 1;
		A_k(9,10) = 1;

		A_k(2,:) = A_acc_num(1,:);
		A_k(4,:) = A_acc_num(2,:);
		A_k(6,:) = A_acc_num(3,:);
		A_k(8,:) = A_acc_num(4,:);
		A_k(10,:) = A_acc_num(5,:);

		B_k(2,:) = B_acc_num(1,:);
		B_k(4,:) = B_acc_num(2,:);
		B_k(6,:) = B_acc_num(3,:);
		B_k(8,:) = B_acc_num(4,:);
		B_k(10,:) = B_acc_num(5,:);

		A_L_grid(:,:,i,j) = A_k;
		B_L_grid(:,:,i,j) = B_k;

		% 连续系统离散化
		sys_c = ss(A_k, B_k, eye(10), zeros(10,4));
		sys_d = c2d(sys_c, Ts_val);
		A_d_k = sys_d.A;
		B_d_k = sys_d.B;

		A_d_grid(:,:,i,j) = A_d_k;
		B_d_grid(:,:,i,j) = B_d_k;

		% 基于 Q, R 的离散 LQR 增益
		try
			[K_k, P_k] = dlqr(A_d_k, B_d_k, Q, R);
			K_grid(:,:,i,j) = K_k;
			P_grid(:,:,i,j) = P_k;
		catch
			% 某些工况不可解时保留 NaN
            K_grid(:,:,i,j) = nan(4,10);
            P_grid(:,:,i,j) = nan(10,10);
            disp(['LQR 不可解: h_l = ', num2str(h_l), ' m, h_r = ', num2str(h_r), ' m']);
		end
	end
end

%% 6) 对K, A, B矩阵进行多项式拟合（poly33）
% 变量映射到另一工程的命名方式
K_LQR = permute(K_grid, [3, 4, 1, 2]);      % N x N x 4 x 10
A_L_all = permute(A_L_grid, [3, 4, 1, 2]);  % N x N x 10 x 10
B_L_all = permute(B_L_grid, [3, 4, 1, 2]);  % N x N x 10 x 4
U_d_all = permute(U_d_grid, [2, 3, 1]);      % N x N x 4

% 提取 x 和 y 坐标轴
x_axis = h_ls;
y_axis = h_ls;
[X, Y] = meshgrid(x_axis, y_axis);
xdata = X(:);
ydata = Y(:);

disp('正在对LQR增益矩阵(K)进行多项式拟合...');
fitpolymat_kLQR = cell(4, 10);
for i=1:4
	for j=1:10
		zdata = reshape(K_LQR(:,:,i,j), [], 1);
		valid = isfinite(zdata);
		if nnz(valid) >= 10
			fitpolymat_kLQR{i,j} = fit([xdata(valid), ydata(valid)], zdata(valid), 'poly33', 'Normalize', 'off');
		else
			fitpolymat_kLQR{i,j} = struct('p00',nan,'p10',nan,'p01',nan,'p20',nan,'p11',nan,'p02',nan,'p30',nan,'p21',nan,'p12',nan,'p03',nan);
		end
	end
end
disp('K矩阵拟合完成。');

disp('正在对状态矩阵(A)进行多项式拟合...');
fitpolymat_kA_L = cell(10, 10);
for i=1:10
	for j=1:10
		zdata = reshape(A_L_all(:,:,i,j), [], 1);
		fitpolymat_kA_L{i,j} = fit([xdata, ydata], zdata, 'poly33', 'Normalize', 'off');
	end
end
disp('A矩阵拟合完成。');

disp('正在对输入矩阵(B)进行多项式拟合...');
fitpolymat_kB_L = cell(10, 4);
for i=1:10
	for j=1:4
		zdata = reshape(B_L_all(:,:,i,j), [], 1);
		fitpolymat_kB_L{i,j} = fit([xdata, ydata], zdata, 'poly33', 'Normalize', 'off');
	end
end
disp('B矩阵拟合完成。');

disp('正在对前馈矩阵(U_d)进行多项式拟合...');
fitpolymat_kU_d = cell(4, 1);
for i=1:4
	zdata = reshape(U_d_all(:,:,i), [], 1);
	valid = isfinite(zdata);
	if nnz(valid) >= 10
		fitpolymat_kU_d{i,1} = fit([xdata(valid), ydata(valid)], zdata(valid), 'poly33', 'Normalize', 'off');
	else
		fitpolymat_kU_d{i,1} = struct('p00',nan,'p10',nan,'p01',nan,'p20',nan,'p11',nan,'p02',nan,'p30',nan,'p21',nan,'p12',nan,'p03',nan);
	end
end
disp('U_d矩阵拟合完成。');

%% 7) 将系数写入头文件
disp('正在将系数写入头文件 "wholebody.hpp"...');
if ~exist('name', 'var')
	name = 'wholebody';
end
hpp_file = fullfile(output_dir, 'wholebody.hpp');
fileID = fopen(hpp_file,'w');

fprintf(fileID,"%s\n","#ifndef WHOLEBODY_HPP");
fprintf(fileID,"%s\n","#define WHOLEBODY_HPP");
fprintf(fileID,"%s\n","#pragma once");
fprintf(fileID,"%s%s\n","/*",name);
fprintf(fileID,"%s\n","X=[s,ds,phi,dphi,theta_l_l,dtheta_l_l,theta_l_r,dtheta_l_r,theta_b,dtheta_b];");
fprintf(fileID,"%s\n","u=[T_w_l,T_w_r,T_b_l,T_b_r];");
fprintf(fileID,"%s\n","LQR coff:");
fprintf(fileID,"%s","cost X:");
fprintf(fileID,"[%f %f %f %f %f %f %f %f %f %f]\n",cost_x(1),cost_x(2),cost_x(3), ...
	cost_x(4),cost_x(5),cost_x(6), ...
	cost_x(7),cost_x(8),cost_x(9), ...
	cost_x(10));
fprintf(fileID,"%s","cost u:");
fprintf(fileID,"[%f %f %f %f]\n",cost_u(1),cost_u(2),cost_u(3),cost_u(4));
fprintf(fileID,"%s\n","*/");

fprintf(fileID,"%s\n",'/* mature contorller LQR matrix polynomial coefficient */');
fprintf(fileID,"%s\n",'static const float kMatureLqrPoly_whole[4][10][10] = {');
for i=1:4
	fprintf(fileID,"%s\n",'    {');
	for j=1:10
		fprintf(fileID,"        {%f,%f,%f,%f,%f,%f,%f,%f,%f,%f},\n", ...
			fitpolymat_kLQR{i,j}.p00,fitpolymat_kLQR{i,j}.p10,fitpolymat_kLQR{i,j}.p01, ...
			fitpolymat_kLQR{i,j}.p20,fitpolymat_kLQR{i,j}.p11,fitpolymat_kLQR{i,j}.p02, ...
			fitpolymat_kLQR{i,j}.p30,fitpolymat_kLQR{i,j}.p21,fitpolymat_kLQR{i,j}.p12, ...
			fitpolymat_kLQR{i,j}.p03);
	end
	fprintf(fileID,"%s\n",'    },');
end
fprintf(fileID,"%s\n",'};');


fprintf(fileID,"%s\n",'/* mature contorller A_L matrix polynomial coefficient */');
fprintf(fileID,"%s\n",'static const float kA_LPoly_whole[10][10][10] = {');
for i=1:10
	fprintf(fileID,"%s\n",'    {');
	for j=1:10
		fprintf(fileID,"        {%f,%f,%f,%f,%f,%f,%f,%f,%f,%f},\n",  ...
			fitpolymat_kA_L{i,j}.p00,fitpolymat_kA_L{i,j}.p10,fitpolymat_kA_L{i,j}.p01, ...
			fitpolymat_kA_L{i,j}.p20,fitpolymat_kA_L{i,j}.p11,fitpolymat_kA_L{i,j}.p02, ...
			fitpolymat_kA_L{i,j}.p30,fitpolymat_kA_L{i,j}.p21,fitpolymat_kA_L{i,j}.p12, ...
			fitpolymat_kA_L{i,j}.p03);
	end
	fprintf(fileID,"%s\n",'    },');
end
fprintf(fileID,"%s\n",'};');

fprintf(fileID,"%s\n",'/* mature contorller B_L matrix polynomial coefficient */');
fprintf(fileID,"%s\n",'static const float kB_LPoly_whole[10][4][10] = {');
for i=1:10
	fprintf(fileID,"%s\n",'    {');
	for j=1:4
		fprintf(fileID,"        {%f,%f,%f,%f,%f,%f,%f,%f,%f,%f},\n",  ...
			fitpolymat_kB_L{i,j}.p00,fitpolymat_kB_L{i,j}.p10,fitpolymat_kB_L{i,j}.p01, ...
			fitpolymat_kB_L{i,j}.p20,fitpolymat_kB_L{i,j}.p11,fitpolymat_kB_L{i,j}.p02, ...
			fitpolymat_kB_L{i,j}.p30,fitpolymat_kB_L{i,j}.p21,fitpolymat_kB_L{i,j}.p12, ...
			fitpolymat_kB_L{i,j}.p03);
	end
	fprintf(fileID,"%s\n",'    },');
end
fprintf(fileID,"%s\n",'};');

fprintf(fileID,"%s\n",'/* mature contorller U_d matrix polynomial coefficient */');
fprintf(fileID,"%s\n",'static const float kU_dPoly_whole[4][10] = {');
for i=1:4
	fprintf(fileID,"    {%f,%f,%f,%f,%f,%f,%f,%f,%f,%f},\n",  ...
		fitpolymat_kU_d{i,1}.p00,fitpolymat_kU_d{i,1}.p10,fitpolymat_kU_d{i,1}.p01, ...
		fitpolymat_kU_d{i,1}.p20,fitpolymat_kU_d{i,1}.p11,fitpolymat_kU_d{i,1}.p02, ...
		fitpolymat_kU_d{i,1}.p30,fitpolymat_kU_d{i,1}.p21,fitpolymat_kU_d{i,1}.p12, ...
		fitpolymat_kU_d{i,1}.p03);
end
fprintf(fileID,"%s\n",'};');
fprintf(fileID,"%s\n",'#endif // WHOLEBODY_HPP');
fclose(fileID);
disp('头文件写入完成。');

%% 8) 保存扫描结果
ab_mat_file = fullfile(data_dir, 'AB_scan_leglength.mat');
save(ab_mat_file, 'h_ls', ...
	 'A_L_grid', 'B_L_grid', ...
	 'A_d_grid', 'B_d_grid', ...
	 'U_d_grid', ...
	 'K_grid', 'P_grid', ...
	 'fitpolymat_kLQR', 'fitpolymat_kA_L', 'fitpolymat_kB_L', 'fitpolymat_kU_d');

disp('左右腿长度二维扫描完成。');
disp(['结果已保存到 ', ab_mat_file]);
disp(['采样点数 N = ', num2str(N), ', 组合数 = ', num2str(N*N)]);
valid_cnt = sum(~isnan(K_grid(1,1,:,:)), 'all');
disp(['LQR 可解工况数 = ', num2str(valid_cnt), ' / ', num2str(N*N)]);
