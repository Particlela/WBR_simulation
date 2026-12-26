%% 左右腿长度二维扫描下的 A_L, B_L 计算

%% 1) 载入静态参数与符号模型
run('param_fit.m');
run('lqr.m');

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

%% 2) 腿长采样范围定义
h_min = 0.11;
h_max = 0.33;
h_ls = h_min:0.01:h_max;
N = numel(h_ls);

%% 3) 预分配结果容器（二维腿长网格）
% 维度定义：A_L_grid(:,:,i,j) 对应 h_l = h_ls(i), h_r = h_ls(j)
A_L_grid = zeros(10,10,N,N);
B_L_grid = zeros(10,4,N,N);
A_d_grid = zeros(10,10,N,N);
B_d_grid = zeros(10,4,N,N);
U_d_grid = nan(4,N,N);
K_grid = nan(4,10,N,N);
P_grid = nan(10,10,N,N);

X_eq_grid = zeros(10,N,N);
U_eq_grid = zeros(4,N,N);
residual_grid = zeros(5,N,N);
%% 4) 每个网格点只做数值运算。任一点失败即停止，避免导出不完整的表。
for i = 1:N
    h_l = h_ls(i);
    for j = 1:N
        h_r = h_ls(j);
        lqr_point;
        X_eq_grid(:,i,j) = X_eq_k;
        U_eq_grid(:,i,j) = U_eq_k;
        U_d_grid(:,i,j) = U_d_k;
        residual_grid(:,i,j) = residual_k;
        A_L_grid(:,:,i,j) = A_k;
        B_L_grid(:,:,i,j) = B_k;
        A_d_grid(:,:,i,j) = A_d_k;
        B_d_grid(:,:,i,j) = B_d_k;
        K_grid(:,:,i,j) = K_k;
        P_grid(:,:,i,j) = P_k;
    end
end

%% 5) 对K, A, B矩阵进行多项式拟合（poly33）
% 变量映射到另一工程的命名方式
K_LQR = permute(K_grid, [3, 4, 1, 2]);      % N x N x 4 x 10
A_L_all = permute(A_L_grid, [3, 4, 1, 2]);  % N x N x 10 x 10
B_L_all = permute(B_L_grid, [3, 4, 1, 2]);  % N x N x 10 x 4
U_d_all = permute(U_d_grid, [2, 3, 1]);      % N x N x 4

% 提取 x 和 y 坐标轴
x_axis = h_ls;
y_axis = h_ls;
% 第 1 维为左腿 x，第 2 维为右腿 y。meshgrid 会将两轴交换。
[X, Y] = ndgrid(x_axis, y_axis);
xdata = X(:);
ydata = Y(:);

disp('正在对LQR增益矩阵(K)进行多项式拟合...');
fitpolymat_kLQR = cell(4, 10);
for i=1:4
	for j=1:10
		zdata = reshape(K_LQR(:,:,i,j), [], 1);
		fitpolymat_kLQR{i,j} = fit([xdata,ydata],zdata,'poly33','Normalize','off');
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
	fitpolymat_kU_d{i,1} = fit([xdata,ydata],zdata,'poly33','Normalize','off');
end
disp('U_d矩阵拟合完成。');

%% 6) 将系数写入头文件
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
fprintf(fileID,"%s\n","poly33 x=left, y=right [m]. U=K*(command-X)+Ud; Ud=Ueq+K*Xeq.");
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
		fprintf(fileID,"        {%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g},\n", ...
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
		fprintf(fileID,"        {%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g},\n",  ...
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
		fprintf(fileID,"        {%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g},\n",  ...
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
	fprintf(fileID,"    {%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g},\n",  ...
		fitpolymat_kU_d{i,1}.p00,fitpolymat_kU_d{i,1}.p10,fitpolymat_kU_d{i,1}.p01, ...
		fitpolymat_kU_d{i,1}.p20,fitpolymat_kU_d{i,1}.p11,fitpolymat_kU_d{i,1}.p02, ...
		fitpolymat_kU_d{i,1}.p30,fitpolymat_kU_d{i,1}.p21,fitpolymat_kU_d{i,1}.p12, ...
		fitpolymat_kU_d{i,1}.p03);
end
fprintf(fileID,"%s\n",'};');
fprintf(fileID,"%s\n",'#endif // WHOLEBODY_HPP');
fclose(fileID);
disp('头文件写入完成。');

%% 7) 保存扫描结果
ab_mat_file = fullfile(data_dir, 'AB_scan_leglength.mat');
save(ab_mat_file, 'h_ls', ...
	 'A_L_grid', 'B_L_grid', ...
	 'A_d_grid', 'B_d_grid', ...
	 'U_d_grid', 'X_eq_grid', 'U_eq_grid', 'residual_grid', ...
	 'K_grid', 'P_grid', ...
	 'fitpolymat_kLQR', 'fitpolymat_kA_L', 'fitpolymat_kB_L', 'fitpolymat_kU_d');

disp('左右腿长度二维扫描完成。');
disp(['结果已保存到 ', ab_mat_file]);
disp(['采样点数 N = ', num2str(N), ', 组合数 = ', num2str(N*N)]);
valid_cnt = sum(~isnan(K_grid(1,1,:,:)), 'all');
disp(['LQR 可解工况数 = ', num2str(valid_cnt), ' / ', num2str(N*N)]);
verify_lqr();
