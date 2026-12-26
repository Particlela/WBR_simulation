g_val = 9.8;        % 重力加速度 (m/s^2)
Ts_val = 0.001;        % 控制周期 (s)

%% 几何参数 (m)
R_w_val = 0.06;        % 驱动轮半径
R_l_val = 0.221;       % 驱动轮半轮距
z_c_val = 0.01;     % 机体质心到左右腿连线中心的垂直距离偏移  % 需根据载弹量调整
x_c_val = -0.015;        % 机体质心到左右腿连线中心的水平距离偏移 % 需根据载弹量调整
l_c_val = sqrt(x_c_val^2 + z_c_val^2); % 机体质心到左右腿连线中心的距离
phi_c_val = atan2(x_c_val, z_c_val); % 从竖直向上转向车前为正
l_l_val = 0.15;        % 左腿长度
l_r_val = 0.15;        % 右腿长度
l_w_l_val = sqrt(0.07^2 + 0.1^2);     % 左轮轴到左腿质心的距离
l_w_r_val = sqrt(0.07^2 + 0.1^2);     % 右轮轴到右腿质心的距离
l_b_l_val = sqrt(0.07^2 + 0.04^2);     % 左腿髋关节到左腿质心的距离
l_b_r_val = sqrt(0.07^2 + 0.04^2);     % 右腿髋关节到右腿质心的距离

%% 质量参数 (kg)
m_w_val = 0.3;        % 单个驱动轮(转子)质量
m_l_l_val = 2.0;        % 单条腿部(连杆)质量
m_l_r_val = 2.0;        % 单条腿部(连杆)质量
m_b_val = 20;       % 机体质量  % 需根据载弹量调整

%% 转动惯量 (kg*m^2)
I_w_val = 0.008;   % 驱动轮转动惯量 
I_b_val = 0.5 + m_b_val * x_c_val^2;  % 机体质心 Pitch (Y) 轴转动惯量  % 需根据载弹量调整
I_zz_val = 0.7;  % 锁定构型下整机绕髋中点的 Yaw 惯量  % 需根据载弹量调整
I_l_l_val = 0.03;        % 左腿转动惯量 (对质心)
I_l_r_val = 0.03;        % 右腿转动惯量 (对质心)

%% 拟合参数 (基于实验数据拟合得到的线性模型参数)
% 自变量：腿长 l (髋关节到轮轴距离, 单位: m)
l_1D_vec = [0.11,0.13,0.15,0.18,0.21,0.24,0.27,0.30,0.33];

% 因变量 1：l_w_y (轮轴中心到腿部质心沿腿轴线的投影距离, 单位: m)
lw_y_1D_vec = [0.09,0.10,0.11,0.12,0.13,0.15,0.16,0.18,0.20];

% 因变量 2：l_b_y (髋关节中心到腿部质心沿腿轴线的投影距离, 单位: m)
% 注：理论上应满足 lw_y + lb_y = l。如果测量数据有偏差，这里也会进行拟合。
lb_y_1D_vec = [0.02,0.03,0.04,0.06,0.08,0.09,0.11,0.12,0.13];

% 因变量 3：delta (腿部质心偏离腿轴线的垂直距离, 单位: m)
% 向前偏置为正。对于非对称腿部结构，此项随腿长变化可能非线性。
delta_1D_vec = [-0.066,-0.067,-0.067,-0.066,-0.064,-0.062,-0.059,-0.055,-0.051];

% 因变量 4：I_leg (腿部组件绕自身质心的转动惯量, 单位: kg*m^2)
% 注意：仅包含腿部零件，不包含轮子转子。
Ileg_1D_vec = [0.021,0.022,0.023,0.025,0.026,0.029,0.031,0.034,0.036];

% 计算腿部质心位置与腿轴线的距离（即腿部质心相对于腿轴线的实际位置），以及腿部质心相对于髋关节的实际位置。
lb_1D_vec = zeros(size(l_1D_vec));
lw_1D_vec = zeros(size(l_1D_vec));
for i = 1:length(l_1D_vec)
    lw_1D_vec(i) = sqrt(lw_y_1D_vec(i)^2 + delta_1D_vec(i)^2);
    lb_1D_vec(i) = sqrt(lb_y_1D_vec(i)^2 + delta_1D_vec(i)^2);
end

%% lqr参数 （需要根据实际情况调整）
cost_x=[600 1000 5000 80 15 2 15 2 90000 500];
cost_u=[50 50 1 1];

Q = diag(cost_x);
R = diag(cost_u);

%% 保存静态参数到 MAT 文件（上一级 data 目录）
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
project_dir = fileparts(script_dir);
data_dir = fullfile(project_dir, 'data');
if ~exist(data_dir, 'dir')
    mkdir(data_dir);
end

static_param_file = fullfile(data_dir, 'static_params.mat');
% 仅保存建模参数，避免将上一次仿真的 *_val 变量写入开源数据。
param_vars = {'g_val','Ts_val','R_w_val','R_l_val','x_c_val','z_c_val','l_c_val','phi_c_val', ...
    'l_l_val','l_r_val','l_w_l_val','l_w_r_val','l_b_l_val','l_b_r_val', ...
    'm_w_val','m_l_l_val','m_l_r_val','m_b_val','I_w_val','I_b_val','I_zz_val', ...
    'I_l_l_val','I_l_r_val','l_1D_vec','lw_y_1D_vec','lb_y_1D_vec','delta_1D_vec', ...
    'Ileg_1D_vec','lb_1D_vec','lw_1D_vec','cost_x','cost_u','Q','R'};
save(static_param_file, param_vars{:});
fprintf('静态参数已保存到: %s\n', static_param_file);