function fw = ffd_fw(p)
%FFD_FW 固件口径小公式整合：k(l) / tau / theta_max / cog_height / theta_geom
%
%   fw = ffd_fw(p)
%
%   返回函数句柄，字段与固件 chassis.hpp 静态函数一一对应：
%     fw.cog_h(l)      整车质心高度 H(l)              CalcSystemCogHeight
%     fw.k_raw(l)      单位加速度所需摆角的纯公式值   H*M/(g*m_swing*l)
%     fw.k(l)          含标定系数的 k(l)              CalcThetaPerAcc
%     fw.tau(l)        前馈一阶滤波时间常数(随腿长插值) LerpByHeight
%     fw.theta_max(l)  前馈摆角上限                    CalcThetaFfdMax
%     fw.theta_geom(l) 几何硬上限 acos(h/kCmdHeightMax) CalcThetaGeomMax
%
%   原实现分散在 ffd_cog_height.m / ffd_k_ffd.m / ffd_tau_at.m /
%   ffd_theta_max.m / ffd_theta_geom.m 五个文件里，内容相同，此处整合为一个
%   文件：仿真只用这一处实现，不会出现"改了一个文件、另一个忘了改"的漂移。
%   字段带 _deg 的说明见 ffd_params.m，_deg 后缀在 ffd_apply / ffd_sweep 里自动换算。

leg_mass = p.kWheelMass + p.kLegMass;
total    = p.kBodyMass + 2 * leg_mass;

mode = 'body';
if isfield(p, 'kThetaFfdSwingMassMode') && ~isempty(p.kThetaFfdSwingMassMode)
    mode = p.kThetaFfdSwingMassMode;
end
switch mode
    case 'body', m_swing = p.kBodyMass;
    case 'legs', m_swing = p.kBodyMass + leg_mass;
    otherwise
        error('ffd_fw:massMode', 'kThetaFfdSwingMassMode 只能是 body/legs，收到 "%s"', mode);
end

fw = struct();
fw.cog_h = @(l) local_cog_height(l, p);
fw.k_raw = @(l) local_k_raw(l, p, m_swing, total);
fw.k     = @(l) local_k_raw(l, p, m_swing, total) .* local_calib(l, p);
fw.tau   = @(l) local_tau(l, p);
fw.theta_geom = @(l) local_theta_geom(l, p);
fw.theta_max  = @(l) local_theta_max(l, p);
end

% ================================================================ 实现

function H = local_cog_height(leg_len, p)
% chassis.hpp CalcSystemCogHeight
leg_mass = p.kWheelMass + p.kLegMass;
total = p.kBodyMass + 2 * leg_mass;
wheel_r = p.kWheelDiam * 0.5;
H = (p.kBodyMass * (p.kBodyCogHeightAboveHip + leg_len + wheel_r) + ...
     2 * leg_mass * (leg_len + wheel_r) * 0.5) / total;
end

function k = local_k_raw(leg_len, p, m_swing, total)
% chassis.hpp CalcThetaPerAcc 的不含标定系数部分 H(l)*M/(g*m_swing*l)
% m_swing 由 kThetaFfdSwingMassMode 决定：
%   'body'  旧固件，分母只有机体质量 m_b。忽略了腿质心同样随摆角前移，k 偏大
%           11% 左右且随腿长漂移，要靠常数标定系数吸收。
%   'legs'  分母 m_b + (m_w+m_l)，与 ffd_geom 的精确解在 h=0.12~0.32 差 <1.2%，
%           标定系数因此是接近 1 的真无量纲量。
l = max(leg_len, p.kCmdHeightMin);
k = local_cog_height(l, p) .* total ./ (p.kGravAcc * m_swing .* l);
end

function calib = local_calib(l, p)
% 标定系数：值表存在就按腿长插值(与固件 LerpByHeight 一致)，否则用标量。
% ffd_apply 在覆盖 kThetaFfdCalibScale 标量时会清空值表，让标量生效。
calib = p.kThetaFfdCalibScale;
if isfield(p, 'kThetaFfdCalibValLut') && ~isempty(p.kThetaFfdCalibValLut)
    calib = local_lerp(l, p.kThetaFfdCalibHeightLut, p.kThetaFfdCalibValLut);
end
end

function tau = local_tau(h, p)
% 前馈一阶滤波时间常数。与固件一致：存在值表就按腿长插值，否则用标量。
if isfield(p, 'kThetaFfdTauValLut') && ~isempty(p.kThetaFfdTauValLut)
    tau = local_lerp(h, p.kThetaFfdTauHeightLut, p.kThetaFfdTauValLut);
else
    tau = p.kThetaFfdTau;
end
end

function v = local_lerp(h, hl, vl)
% 与固件 LerpByHeight 一致：线性插值，两端取端点值不外推
if h <= hl(1), v = vl(1); return; end
if h >= hl(end), v = vl(end); return; end
v = interp1(hl, vl, h, 'linear');
end

function th = local_theta_geom(h, p)
% chassis.hpp CalcThetaGeomMax
% 摆腿时固件按 l = h / cos(theta) 下发腿长以保持髋高不变(chassis.cpp:2290)，
% 故沿腿长度 l 不得超过五连杆行程 kCmdHeightMax：
%     h / cos(theta) <= kCmdHeightMax   ->   theta <= acos(h / kCmdHeightMax)
% 这条限制随腿长收紧(h=0.12 时 69.9°、h=0.30 时 31°、h=0.35 时 0°)，
% 与 ffd_geom().th_geom_max 同式(那边是精确几何模型里的同一件事，用于校核)。
th = acos(min(max(h / p.kCmdHeightMax, 0), 1));
end

function tm = local_theta_max(leg_len, p)
% chassis.hpp CalcThetaFfdMax，三种形状由 p.kThetaFfdMaxMode 选：
%
%   'cutoff'  旧固件：kThetaFfdMaxLowLeg 在 kThetaFfdCutoffHeight(=kFlightHeight
%             =0.23) 处线性衰减到 0。只用于复现基线，别拿它调参。
%   'flat'    上限与腿长无关，就是 kThetaFfdMaxLowLeg，只被几何上限压。
%   'lerp'    两端线性插值 kThetaFfdMaxLowLeg -> kThetaFfdMaxHighLeg，再被几何
%             上限压。这是要写进板子的形状。
%
%   为什么弃用 'cutoff'：产生同一加速度所需摆角随腿长只是缓降(ffd_geom:
%   2.5 m/s^2 需要 25.1°@h=0.12 -> 19.1°@h=0.32)，而 'cutoff' 让上限陡降到 0
%   (12°@0.12 -> 0°@0.23)。斜率不匹配导致长腿前馈被砍到几乎为零，减速全靠 LQR
%   事后补，实测摆角峰值反而更大。

mode = 'cutoff';
if isfield(p, 'kThetaFfdMaxMode') && ~isempty(p.kThetaFfdMaxMode)
    mode = p.kThetaFfdMaxMode;
end

switch mode
    case 'cutoff'
        tm = local_cutoff(leg_len, p);
        return;   % 旧形状不叠几何上限，保持与旧固件逐位一致
    case 'flat'
        tm = p.kThetaFfdMaxLowLeg;
    case 'lerp'
        span = p.kCmdHeightMax - p.kCmdHeightMin;
        if span <= 1e-6
            tm = p.kThetaFfdMaxLowLeg;
        else
            h = min(max(leg_len, p.kCmdHeightMin), p.kCmdHeightMax);
            r = (h - p.kCmdHeightMin) / span;
            tm = p.kThetaFfdMaxLowLeg + r * (p.kThetaFfdMaxHighLeg - p.kThetaFfdMaxLowLeg);
        end
    otherwise
        error('ffd_fw:maxMode', 'kThetaFfdMaxMode 只能是 cutoff/flat/lerp，收到 "%s"', mode);
end

tm = min(tm, p.kThetaFfdGeomMargin * local_theta_geom(leg_len, p));
tm = max(tm, 0);
end

function tm = local_cutoff(leg_len, p)
if leg_len >= p.kThetaFfdCutoffHeight
    tm = 0;
    return;
end
span = p.kThetaFfdCutoffHeight - p.kCmdHeightMin;
if span <= 1e-6
    tm = 0;
    return;
end
ratio = min(max((leg_len - p.kCmdHeightMin) / span, 0), 1);
tm = p.kThetaFfdMaxLowLeg * (1 - ratio);
end
