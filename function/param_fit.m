% 加载原始参数与实验数据
run('param.m');

% 输出目录（上一级目录）
script_dir = fileparts(mfilename('fullpath'));
project_dir = fileparts(script_dir);
data_dir = fullfile(project_dir, 'data');
if ~exist(data_dir, 'dir')
	mkdir(data_dir);
end

% 自变量
x = l_1D_vec(:);

% 待拟合因变量
y_lb = lb_1D_vec(:);
y_lw = lw_1D_vec(:);
y_Ileg = Ileg_1D_vec(:);

% 一维三次多项式拟合（poly3）
p_lb = polyfit(x, y_lb, 3);
p_lw = polyfit(x, y_lw, 3);
p_Ileg = polyfit(x, y_Ileg, 3);

% 拟合曲线采样
x_fit = linspace(min(x), max(x), 300)';
y_lb_fit = polyval(p_lb, x_fit);
y_lw_fit = polyval(p_lw, x_fit);
y_Ileg_fit = polyval(p_Ileg, x_fit);

% 原始点对应的拟合值与R^2
y_lb_hat = polyval(p_lb, x);
y_lw_hat = polyval(p_lw, x);
y_Ileg_hat = polyval(p_Ileg, x);

R2_lb = 1 - sum((y_lb - y_lb_hat).^2) / sum((y_lb - mean(y_lb)).^2);
R2_lw = 1 - sum((y_lw - y_lw_hat).^2) / sum((y_lw - mean(y_lw)).^2);
R2_Ileg = 1 - sum((y_Ileg - y_Ileg_hat).^2) / sum((y_Ileg - mean(y_Ileg)).^2);

% 可视化
figure('Name', 'poly3 一维拟合结果', 'Color', 'w');

subplot(3,1,1);
plot(x, y_lb, 'ko', 'MarkerFaceColor', [0.2 0.6 0.8], 'DisplayName', '原始数据');
hold on;
plot(x_fit, y_lb_fit, 'r-', 'LineWidth', 1.8, 'DisplayName', 'poly3 拟合');
grid on;
xlabel('l\_1D\_vec (m)');
ylabel('lb\_1D\_vec (m)');
title(sprintf('lb\\_1D\\_vec 拟合 (R^2 = %.6f)', R2_lb));
legend('Location', 'best');

subplot(3,1,2);
plot(x, y_lw, 'ko', 'MarkerFaceColor', [0.3 0.7 0.4], 'DisplayName', '原始数据');
hold on;
plot(x_fit, y_lw_fit, 'r-', 'LineWidth', 1.8, 'DisplayName', 'poly3 拟合');
grid on;
xlabel('l\_1D\_vec (m)');
ylabel('lw\_1D\_vec (m)');
title(sprintf('lw\\_1D\\_vec 拟合 (R^2 = %.6f)', R2_lw));
legend('Location', 'best');

subplot(3,1,3);
plot(x, y_Ileg, 'ko', 'MarkerFaceColor', [0.9 0.6 0.3], 'DisplayName', '原始数据');
hold on;
plot(x_fit, y_Ileg_fit, 'r-', 'LineWidth', 1.8, 'DisplayName', 'poly3 拟合');
grid on;
xlabel('l\_1D\_vec (m)');
ylabel('Ileg\_1D\_vec (kg·m^2)');
title(sprintf('Ileg\\_1D\\_vec 拟合 (R^2 = %.6f)', R2_Ileg));
legend('Location', 'best');

% 保存拟合系数与评价指标到 MAT 文件
fit_mat_file = fullfile(data_dir, 'fit_coeff_poly3.mat');
save(fit_mat_file, 'p_lb', 'p_lw', 'p_Ileg', 'R2_lb', 'R2_lw', 'R2_Ileg');
fprintf('拟合系数已保存到: %s\n', fit_mat_file);