function p = ffd_params(varargin)
%FFD_PARAMS 腿摆角前馈仿真参数集，与固件常量一一对应
%
%   机械常量已同步为本工程 Matlab/function/param.m 的整车参数
%   (g=9.8, m_b=20 kg, m_w=0.3 kg, m_l=2.0 kg)，与被控对象数据
%   data/AB_scan_leglength.mat 自洽。控制常量沿用源工程的调参结果
%   (kThetaFfdCalibScale 表、tau 表等)作为起始点 —— 本工程首次使用时建议
%   用 ffd_tune.m / ffd_sweep.m 重新扫一遍，确认这些值在改质量分布后仍成立。
%
%   用法：
%     ffd_params()        当前参数(默认)
%     ffd_params('legacy')改动前的旧固件参数，仅用于回归对比基线
%
%   随腿长插值的字段(kThetaFfdCalibScale / kThetaFfdTau)以"高度表 + 值表"给出
%   (与固件 *_HeightLut / *_ValLut 对应)。仿真在单个腿长下运行时用 fw.k / fw.tau
%   按当前高度插值。若用 ffd_apply 覆盖这些标量字段，会自动清空对应值表。

legacy = nargin >= 1 && strcmp(varargin{1}, 'legacy');
d2r = @(x) x * pi / 180;

%% 机械/物理常量 (同步自 function/param.m 与 chassis_params.hpp)
p.kCtrlPeriod = 0.001;
p.kGravAcc    = 9.8;
p.kWheelDiam  = 0.120;
p.kWheelMass  = 0.3;      % m_w_val
p.kLegMass    = 2.0;      % m_l_val
p.kBodyMass   = 20.0;     % m_b_val
p.kBodyCogHeightAboveHip = 0.080;

%% 速度/加速度上限
p.kMaxMovingSpeed     = 2.8;
p.kMaxMovingBackCoff  = 2.5 / 2.8;
p.kMaxCmdMovingAcc    = 2.2;
p.kMaxCmdMovingDecAcc = 2.5;

%% 腿长
p.kCmdHeightMin = 0.12;
p.kCmdHeightMid = 0.15;
p.kCmdHeightMax = 0.35;
p.kFlightHeight = 0.23;
p.kMaxDH        = 0.7;         % cmd_.height_f 的斜坡速率 (m/s)

%% 纵向轨迹
p.kLongTrajRefZeroSnap       = 0.03;
p.kLongTrajPosHoldEnterSpeed = 0.18;
p.kCmdMovingVelEps           = 1e-4;

%% 腿摆角前馈 —— 调参的主要对象
p.kThetaFfdDemandFullRatio = 0.35;
p.kThetaFfdGeomMargin = 0.55;  % 几何上限 acos(h/kCmdHeightMax) 的使用比例

if legacy
    % ---- 改动前的旧固件参数，仅作回归基线 ----
    p.kAccHighLeg         = 1.2;       % 长腿加减速降额下限(硬编码 1.2)
    p.kThetaFfdMaxLowLeg  = d2r(12.0); % 衰减前的上限系数
    p.kThetaFfdCutoffHeight = p.kFlightHeight;  % 上限在此归零
    p.kThetaFfdTau        = 0.07;
    p.kThetaFfdCalibScale = d2r(23.0); % ≈0.4014，旧固件写成 Deg2Rad(23)
    p.kThetaFfdSwingMassMode = 'body'; % 分母只算机体质量，k 偏大 11%
    p.kThetaFfdMaxMode    = 'cutoff';
    p.kThetaFfdMaxHighLeg = d2r(18.0);
    % 旧固件无滞回：开门阈值 == 关门阈值
    p.kThetaFfdDemandDeadband = 0.15;
    p.kThetaFfdDemandEnter    = 0.15;
    p.kThetaFfdCalibHeightLut = [];
    p.kThetaFfdCalibValLut    = [];
    p.kThetaFfdTauHeightLut   = [];
    p.kThetaFfdTauValLut      = [];
else
    % ---- 当前参数(源工程调参后的固件值，作本工程的起始点) ----
    p.kAccHighLeg         = 2.0;       % 长腿降额下限
    p.kThetaFfdMaxLowLeg  = d2r(18.0); % 常数摆角上限(被几何上限压)
    p.kThetaFfdMaxHighLeg = d2r(18.0); % 'lerp' 模式才会用到
    p.kThetaFfdCutoffHeight = p.kFlightHeight;  % 'flat'/'lerp' 下不再使用
    % 随腿长插值的标定系数与滤波时间常数(与固件 *_Lut 对应)。
    % 标定表整体已乘 (m_b+m_leg)/m_b = 1.1141，配合 'legs' 分母，使生效 k 与
    % 旧口径优化值逐点相等(见 chassis_params.hpp 同段注释)。
    p.kThetaFfdCalibScale = 0.5704;    % 兜底标量，仅在值表为空时用
    p.kThetaFfdTau        = 0.058;     % 兜底标量，仅在值表为空时用
    p.kThetaFfdCalibHeightLut = [0.12, 0.18, 0.24, 0.32];
    p.kThetaFfdCalibValLut    = [0.5704, 0.4612, 0.3688, 0.2507];
    p.kThetaFfdTauHeightLut   = [0.12, 0.18, 0.24, 0.32];
    p.kThetaFfdTauValLut      = [0.058, 0.105, 0.148, 0.200];
    p.kThetaFfdSwingMassMode = 'legs';  % 分母 m_b + m_leg，与精确模型差 <1.2%
    p.kThetaFfdMaxMode    = 'flat';     % 变量值 == 生效上限
    % 施密特滞回：开门 0.20 > 关门 0.15
    p.kThetaFfdDemandDeadband = 0.15;
    p.kThetaFfdDemandEnter    = 0.20;
end

%% 前馈模型选择（仿真专有，不是固件常量）
%   'firmware' 固件现在的做法：线性 k(l)*a，k 由 chassis.hpp 的简化式给
%   'exact'    用 ffd_geom 的精确质心模型直接求"要 a 就得摆多少度"
%              含腿质心贡献、指令高度 h 与真实腿长 l=h/cos(th) 的区分、
%              静态质心偏置，且不做小角度线性化
p.FfdModel = 'firmware';
p.kThetaFfdCalibScaleExact = 1.0;   % exact 模型下的标定系数，理论上应为 1
p.kFfdSubtractStatic = true;        % exact 模型是否扣掉静态平衡角(交给 theta_trim_)

%% 刹停后位置环解耦
p.kPosHoldEnterTheta    = d2r(15.0);
p.kPosAuthorityUpRate   = 3.0;
p.kPosAuthorityDownRate = 20.0;

%% 静态配平
p.kThetaTrimKi  = 0.07;
p.kThetaTrimMax = d2r(5.0);

%% 大摆角降权
p.kLegSwingTrackStartTheta   = d2r(30.0);
p.kLegSwingTrackStopTheta    = d2r(45.0);
p.kLegSwingTrackScaleDownRate = 10.0;
p.kLegSwingTrackScaleUpRate   = 1.5;
p.kLegSwingTrackScaleEps      = 1e-3;

%% 控制限幅 (chassis_ctrl_params.hpp)
p.kThetaBodyBias = d2r(0.0);
p.kPitchMaxDAng  = 3.0;
p.kPosMaxBias    = 1.0;
p.kAirPosMaxBias = 0.8;
p.kLQRMaxError   = [1.0, 1.5, d2r(270.0), 3.0];
p.kWheelMaxTq    = 8.0;
p.kJointMaxTq    = 40.0;
end
