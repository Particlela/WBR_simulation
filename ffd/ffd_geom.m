function G = ffd_geom(varargin)
%FFD_GEOM 精确的整机质心几何模型，用于推导摆腿前馈的物理量
%
%   G = ffd_geom()
%
%   数据全部来自 param.m（这辆车比较完整的机械参数），不再用 chassis.hpp 里的
%   简化式。两者的差异见文末"与固件简化模型的差异"。
%
%   ============================ 坐标与约定 ============================
%
%   x 向前为正，z 向上为正，原点取轮子接地点。轮轴在 (0, R_w)。
%
%   摆角 theta：正 = 腿向后摆 = 髋关节相对轮轴向前移。与固件一致。
%
%   关键点(用户指出的)：指令量是 cmd_.height，即髋关节的**垂直**高度 h；
%   真正的腿长(轮轴到髋关节的距离)是 l = h / cos(theta)。固件 chassis.cpp:2290
%       leg_ref_state_.height = (cmd_.height_f + ...) / arm_cos_f32(theta)
%   就是这么下发的，目的正是摆腿时把车身高度保持住(车身平)。
%   所以：
%     - 力臂用 l = h/cos(theta)，是斜的那条边
%     - 重心高度用 h，是竖直的那条边
%     - LQR 增益表按 leg_curr_state_.height 查，那是 l，不是 h
%
%   ============================ 返回的函数 ============================
%
%   G.l_of(h, th)        -> 沿腿长度 l = h/cos(th)
%   G.cog(h, th)         -> [x_cog, z_cog] 整机质心，相对接地点(z 已含 R_w)
%   G.k_lin(h)           -> 单位加速度所需摆角的线性化系数 rad/(m/s^2)
%   G.theta_req(h, a)    -> 精确解：达到加速度 a 所需的摆角(rad)，含静态偏置
%   G.theta_static(h)    -> a=0 时的平衡摆角，即静态质心偏置要吃掉的角度
%   G.a_of_theta(h, th)  -> 摆角 th 对应的稳态加速度(theta_req 的反函数)
%   G.th_geom_max(h)     -> 几何上限：l 不得超过 kCmdHeightMax
%   G.lw_y(l), G.delta(l), G.l_b(l), G.I_leg(l)  -> 腿部几何/惯量拟合
%   G.M, G.m_b, G.m_l, G.m_w, G.R_w, G.g, G.l_c, G.phi_c
%
%   ============================ 力学 ============================
%
%   准静态(车身不俯仰)下要产生加速度 a，整机质心必须相对接地点前移，使重力矩
%   与惯性力矩平衡：
%       M*a*H = M*g*x_cog   ->   x_cog(h,theta) = (a/g) * H(h,theta)
%   theta 同时出现在两边(且 l 随 theta 变)，故用一维求根精确解，不做线性化。

ip = inputParser;
ip.addParameter('HeightMax', 0.35, @isscalar);   % kCmdHeightMax，几何上限用
ip.parse(varargin{:});
opt = ip.Results;

S = local_load_param();

G = struct();
G.g   = S.g_val;
G.R_w = S.R_w_val;
G.m_w = S.m_w_val;
G.m_l = S.m_l_l_val;
G.m_b = S.m_b_val;
G.M   = G.m_b + 2*G.m_l + 2*G.m_w;
G.l_c = S.l_c_val;
G.phi_c = S.phi_c_val;
G.height_max = opt.HeightMax;

% 机体质心相对髋关节的偏置(theta_b = 0 时)。注意 param.m 的注释把 x_c/z_c 的
% 水平/垂直说反了，以 equation.m 的用法为准：
%   z 向偏置 = l_c*cos(phi_c)，x 向偏置 = l_c*sin(phi_c)
G.body_dz = G.l_c * cos(G.phi_c);
G.body_dx = G.l_c * sin(G.phi_c);

%% 腿部几何随腿长的拟合(poly3，与 param_fit.m 同法，但拟合的是投影量)
l_vec = S.l_1D_vec(:);
p_lwy   = polyfit(l_vec, S.lw_y_1D_vec(:), 3);
p_lby   = polyfit(l_vec, S.lb_y_1D_vec(:), 3);
p_delta = polyfit(l_vec, S.delta_1D_vec(:), 3);
p_Ileg  = polyfit(l_vec, S.Ileg_1D_vec(:), 3);

G.lw_y  = @(l) polyval(p_lwy, l);
G.lb_y  = @(l) polyval(p_lby, l);
G.delta = @(l) polyval(p_delta, l);
G.I_leg = @(l) polyval(p_Ileg, l);
G.l_fit_range = [min(l_vec), max(l_vec)];

%% 几何
G.l_of = @(h, th) h ./ cos(th);
G.cog  = @(h, th) local_cog(G, h, th);
G.k_lin = @(h) local_k_lin(G, h);
G.th_geom_max = @(h) local_th_geom_max(h, opt.HeightMax);
G.theta_req = @(h, a) local_theta_req(G, h, a);
G.theta_static = @(h) local_theta_req(G, h, 0);
G.a_of_theta = @(h, th) local_a_of_theta(G, h, th);
end

% ================================================================ 实现

function S = local_load_param()
% 跑 param.m 取机械参数。param.m 会往 data/ 写 mat 并打印，故在函数作用域里跑，
% 且优先读已有的 mat 避免重复输出。
here = fileparts(mfilename('fullpath'));
proj = fileparts(here);
mat = fullfile(proj, 'data', 'static_params.mat');
if isfile(mat)
    S = load(mat);
else
    old = pwd;
    cd(here);
    evalc('run(''param.m'')');   % 吞掉打印
    cd(old);
    S = load(mat);
end
end

function [x_cog, z_cog] = local_cog(G, h, th)
% 整机质心，相对接地点。z 含轮子半径。
%
% 髋关节：轮轴 + 沿腿方向。腿向后摆(th>0)时髋关节向前，故 x 用 +sin。
%   hip = (l*sin(th), R_w + l*cos(th)) = (h*tan(th), R_w + h)
% 髋关节的垂直高度恒为 R_w + h —— 这正是"/cos 保持车身平"的效果。
l = G.l_of(h, th);
hip_x = l .* sin(th);
hip_z = G.R_w + h;

% 机体质心：髋关节 + 机体偏置。车身不俯仰(theta_b=0)，偏置不随 th 转。
b_x = hip_x + G.body_dx;
b_z = hip_z + G.body_dz;

% 腿质心：沿腿轴线距轮轴 lw_y，再加垂直于腿轴线的偏置 delta
lw = G.lw_y(l);
dl = G.delta(l);
leg_x = lw .* sin(th) + dl .* cos(th);
leg_z = G.R_w + lw .* cos(th) - dl .* sin(th);

% 轮子质心在轮轴上
w_x = 0;
w_z = G.R_w;

x_cog = (G.m_b .* b_x + 2*G.m_l .* leg_x + 2*G.m_w .* w_x) ./ G.M;
z_cog = (G.m_b .* b_z + 2*G.m_l .* leg_z + 2*G.m_w .* w_z) ./ G.M;
end

function k = local_k_lin(G, h)
% 线性化的 k(h) = dtheta/da，在静态平衡点处取数值导数。
% 与固件的解析式 H*M/(g*m_b*l) 对应，但用的是精确质心模型。
th0 = local_theta_req(G, h, 0);
da = 0.05;
th_p = local_theta_req(G, h,  da);
th_m = local_theta_req(G, h, -da);
if any(isnan([th0 th_p th_m]))
    k = NaN;
    return;
end
k = (th_p - th_m) / (2*da);
end

function th = local_theta_req(G, h, a)
% 精确解：求 theta 使 x_cog(h,th) = (a/g) * z_cog(h,th)
%
% 残差在物理区间内单调(前摆使质心前移、且质心高度变化很小)，用 fzero 求根。
% 搜索区间取 ±80°，并被几何上限(l<=height_max)夹住。
th_lim = local_th_geom_max(h, G.height_max);
th_lim = min(th_lim, deg2rad(80));
f = @(t) local_resid(G, h, t, a);
lo = -th_lim;
hi =  th_lim;
f_lo = f(lo);
f_hi = f(hi);
if ~isfinite(f_lo) || ~isfinite(f_hi)
    th = NaN;
    return;
end
if f_lo * f_hi > 0
    % 区间内无根：所需加速度超出该腿长的几何能力，返回最近的端点
    if abs(f_lo) < abs(f_hi)
        th = lo;
    else
        th = hi;
    end
    return;
end
th = fzero(f, [lo hi], optimset('TolX', 1e-10, 'Display', 'off'));
end

function r = local_resid(G, h, th, a)
[x_cog, z_cog] = local_cog(G, h, th);
% 加速度 a 需要质心前移 (a/g)*H。前进加速(a>0)要求质心前移(x_cog>0)，
% 而前进加速对应腿向后摆(th>0)，符号自洽。
r = x_cog - (a / G.g) * z_cog;
end

function a = local_a_of_theta(G, h, th)
% theta_req 的反函数：给定摆角能撑住多大加速度
[x_cog, z_cog] = local_cog(G, h, th);
a = G.g * x_cog ./ z_cog;
end

function th = local_th_geom_max(h, height_max)
% 几何上限：沿腿长度 l = h/cos(th) 不得超过 height_max
% (五连杆的行程限制。h 已经 >= 最小腿长，故 h/height_max <= 1)
r = min(max(h ./ height_max, 0), 1);
th = acos(r);
end

% ==================== 与固件简化模型的差异 ====================
%
% 固件 chassis.hpp:
%   H(l) = [m_b*(cog_h + l + R_w) + 2*m_leg*(l + R_w)/2] / M
%   k(l) = H(l)*M/(g*m_b*l) * kThetaFfdCalibScale
%
% 三处不同：
%
% (1) 固件把 l 当成竖直高度用(H 里直接 +l)，同时又当成力臂用(分母 /l)。
%     真车上这两者不是同一个量：竖直高度是 h，力臂是 l = h/cos(th)。
%     小角度下差异是 cos 的二阶量，12° 时 1/cos = 1.022，只有 2%，可以忽略；
%     但摆到 30° 时 1/cos = 1.155，差 15%，不能忽略。
%
% (2) 固件的 k 分母只有 m_b，即只算机体质量对倾覆力矩的贡献，忽略了腿质心
%     也随摆角前移。两条腿共 4.18 kg，占整机 18%，且腿质心的力臂 lw_y 约为
%     腿长的 0.85 倍，所以这部分贡献不小。忽略它会让 k 偏大(高估所需摆角)。
%
% (3) 固件完全没有静态质心偏置。param.m 的 x_c = -0.08 m 是个很大的水平偏置，
%     对应 a=0 时就需要一个非零的平衡摆角。固件靠 theta_trim_ 慢积分在线补，
%     但那意味着前馈的零点本身是偏的。
%
% kThetaFfdCalibScale ≈ 0.4014 大概就是在实车上把 (1)(2) 的综合误差标定掉的
% 结果 —— 它把 k 缩小 2.5 倍，方向上确实是对的(固件高估了 k)，只是用一个常数
% 去补一个随腿长和摆角变化的误差，必然只在某个工作点准。
