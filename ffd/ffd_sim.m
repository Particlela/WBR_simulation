function out = ffd_sim(scen, p, plant, varargin)
%FFD_SIM 腿摆角前馈 + LQR 闭环仿真，逐 tick 复刻固件 Mature/Ctrl 分支
%
%   out = ffd_sim(scen, p, plant)
%
%   scen : ffd_scenarios() 里的一条工况，需含
%          .name, .T (s), .height (指令腿长 m), .v_cmd (函数句柄 t->m/s),
%          .x0 (可选, 10x1 初始状态)
%   p    : ffd_params() 返回的参数结构
%   plant: ffd_plant() 返回的被控对象/增益表
%
%   可选项:
%     'LegLenFrozen' (true)  被控对象/增益按 cmd_.height_f 取值。固件用的是实测
%                            腿长，但腿长环由独立 PID 跟踪 height_f 且本仿真不含
%                            五连杆，故用 height_f 近似。
%     'Trim' (false)         是否启用 theta_trim_ 慢积分(10s 量级，短工况里基本不动)
%
%   固件对应关系(chassis.cpp)：
%     updateLongitudinalTrajectory  -> local_update_traj
%     calcLegSwingFfd               -> local_leg_swing_ffd
%     pos hold / pos_authority_     -> 主循环内
%     applyLegSwingRefLimit         -> local_apply_ref_limit
%     calcLQROut                    -> local_lqr_out
%
%   状态与固件一致:
%     X = [pos dpos phi dphi theta_l dtheta_l theta_r dtheta_r theta_b dtheta_b]'
%     u = [T_w_l T_w_r T_b_l T_b_r]'

ip = inputParser;
ip.addParameter('LegLenFrozen', true, @islogical);
ip.addParameter('Trim', false, @islogical);
ip.addParameter('LegLenMode', 'proj', @(s) ismember(s, {'cmd', 'proj'}));
ip.parse(varargin{:});
opt = ip.Results;

dt = p.kCtrlPeriod;
n  = round(scen.T / dt);

% 精确几何模型。theta_req 里有 fzero，每 tick 求根太慢，故预先在 (h, a) 网格上
% 建插值表。h 用指令高度(工况内按 kMaxDH 斜坡，范围有限)，a 覆盖加减速上限。
geom = [];
if strcmp(p.FfdModel, 'exact')
    geom = ffd_geom_lut(p);
end

% 固件口径小公式(k/tau/theta_max/cog_height)整合在 ffd_fw 里，取一次复用
fw = ffd_fw(p);

%% ---- 状态初始化 (对应 MatureState::Init) ----
X = zeros(10, 1);
if isfield(scen, 'x0') && ~isempty(scen.x0)
    X = scen.x0(:);
end

% 轨迹状态 (LongitudinalTrajectory)
traj = struct('dpos_ref', X(2), 'requested_vel', 0, 'acc_cmd', 0, ...
              'effective_acc_limit', 0, 'phase', "Hold");

theta_ffd  = 0;
dtheta_ffd = 0;
theta_trim = 0;
demand_scale = 0;
gate_latched = false;
pos_authority = 1.0;
track_scale = 1.0;
pos_hold_active = false;
theta_b_ref = 0;

% 参考状态
ref = zeros(10, 1);
ref(1) = X(1);
ref(2) = X(2);

% cmd_.height_f 从初始腿长斜坡到指令腿长
height_f = scen.height;
if isfield(scen, 'height0') && ~isempty(scen.height0)
    height_f = scen.height0;
end

%% ---- 日志 ----
L = struct();
flds = {'t','pos','dpos','theta_l','dtheta_l','theta_b','dtheta_b','theta_fdb', ...
        'dpos_ref','acc_cmd','acc_limit','theta_ffd','dtheta_ffd','theta_ref', ...
        'theta_trim','demand','demand_scale','theta_max','pos_authority', ...
        'track_scale','pos_err','height_f','k_l','Tw','Tb','pos_hold', ...
        'requested_vel','braking'};
for i = 1:numel(flds)
    L.(flds{i}) = zeros(n, 1);
end

%% ---- 主循环 ----
for k = 1:n
    t = (k-1) * dt;

    % cmd_.height_f 斜坡 (chassis.cpp:2234)
    height_f = local_lim_diff(scen.height, height_f, p.kMaxDH, dt);
    height_f = min(max(height_f, p.kCmdHeightMin), p.kCmdHeightMax);

    % ---- 指令高度 h 与真实腿长 l 的区分 ----
    % cmd_.height_f 是髋关节的**垂直**高度 h。固件 chassis.cpp:2290 下发的是
    %     leg_ref_state_.height = cmd_.height_f / cos(theta)
    % 即真实的沿腿长度 l = h/cos(theta)，这么做正是为了摆腿时车身高度不变(车身平)。
    %
    % 而 LQR 增益表是按 leg_curr_state_.height 查的(lqrcontrol.cpp:94)，也就是
    % 按 l 查，不是按 h 查。摆到 30° 时 l/h = 1.155，查表位置差 15%，不能忽略。
    %   'proj' = 按 l = h/cos(theta) 查表，与固件一致(默认)
    %   'cmd'  = 按 h 查表，即旧版仿真的做法，留作对照
    theta_meas = (X(5) + X(7)) * 0.5;
    if strcmp(opt.LegLenMode, 'proj')
        leg_len = height_f / max(cos(theta_meas), 0.2);
    else
        leg_len = height_f;
    end
    leg_len = min(max(leg_len, p.kCmdHeightMin), p.kCmdHeightMax);
    h_eff = leg_len;

    K  = plant.getK(h_eff, h_eff);
    Ud = plant.getUd(h_eff, h_eff);
    [Ac, Bc] = plant.getAB(h_eff, h_eff);

    %% theta_b 参考 (chassis.cpp:5519)
    theta_b_ref = local_lim_diff(p.kThetaBodyBias, theta_b_ref, p.kPitchMaxDAng, dt);
    theta_b_ref = min(max(theta_b_ref, -0.2), 0.2);
    ref(9)  = theta_b_ref;
    ref(10) = 0;

    %% 大摆角降权 updateLegSwingTrackScale (chassis.cpp:925)
    raw_scale = 1 - local_smoothstep01( ...
        (max(abs(X(5)), abs(X(7))) - p.kLegSwingTrackStartTheta) / ...
        (p.kLegSwingTrackStopTheta - p.kLegSwingTrackStartTheta));
    rate = p.kLegSwingTrackScaleUpRate;
    if raw_scale < track_scale
        rate = p.kLegSwingTrackScaleDownRate;
    end
    track_scale = local_lim_diff(raw_scale, track_scale, rate, dt);
    if track_scale < p.kLegSwingTrackScaleEps
        track_scale = 0;
    end

    %% 速度指令 (chassis.cpp:5551)
    v_cmd = scen.v_cmd(t);
    speed_limit = p.kMaxMovingSpeed;
    requested_speed = v_cmd * track_scale;
    requested_speed = min(max(requested_speed, -speed_limit), speed_limit);

    %% updateLongitudinalTrajectory
    traj = local_update_traj(traj, requested_speed, speed_limit, height_f, p, dt);
    ref(2) = min(max(traj.dpos_ref, -speed_limit), speed_limit);

    %% calcLegSwingFfd
    % 前馈的腿长参数一律用**指令**高度 height_f，不用实测 l：指令量只与操作
    % 意图相关，不会被摆角自身污染，否则 theta -> l -> k(l) -> theta 成环。
    [theta_ffd, dtheta_ffd, demand_scale, theta_max, k_l, gate_latched] = ...
        local_leg_swing_ffd(theta_ffd, height_f, traj, X(2), p, dt, geom, fw, gate_latched);

    % 总钳位留 theta_trim_ 余量 (chassis.cpp:5623)
    theta_cmd_max = fw.theta_max(height_f) + p.kThetaTrimMax;
    theta_cmd = min(max(theta_ffd + theta_trim, -theta_cmd_max), theta_cmd_max);
    ref(5) = theta_cmd;  ref(6) = dtheta_ffd;
    ref(7) = theta_cmd;  ref(8) = dtheta_ffd;

    %% 位置锁定 / pos_authority_ (chassis.cpp:5634)
    braking = strcmp(traj.phase, "BrakeToHold") || strcmp(traj.phase, "BrakeToReverse");
    zero_input = abs(traj.requested_vel) <= p.kCmdMovingVelEps;
    avg_theta = (X(5) + X(7)) * 0.5;
    enter_pos_hold = zero_input && abs(X(2)) < p.kLongTrajPosHoldEnterSpeed && ...
                     abs(avg_theta) < p.kPosHoldEnterTheta;
    if ~zero_input
        pos_hold_active = false;
    end

    if enter_pos_hold && ~pos_hold_active
        ref(1) = X(1);                 % reanchorLongitudinalPosition
        pos_hold_active = true;
    elseif braking && ~pos_hold_active
        ref(1) = X(1);
    elseif abs(ref(2)) > p.kCmdMovingVelEps
        ref(1) = ref(1) + ref(2) * dt;
    end
    ref(1) = min(max(ref(1), X(1) - p.kAirPosMaxBias), X(1) + p.kAirPosMaxBias);

    release_pos_authority = braking && ~pos_hold_active;
    if release_pos_authority
        pos_authority = local_lim_diff(0, pos_authority, p.kPosAuthorityDownRate, dt);
    else
        pos_authority = local_lim_diff(1, pos_authority, p.kPosAuthorityUpRate, dt);
    end

    %% updateThetaTrim (chassis.cpp:1033)
    if opt.Trim && pos_hold_active
        theta_trim = theta_trim + p.kThetaTrimKi * (ref(1) - X(1)) * dt;
        theta_trim = min(max(theta_trim, -p.kThetaTrimMax), p.kThetaTrimMax);
    end

    %% applyLegSwingRefLimit (chassis.cpp:945)
    pos_err_raw = ref(1) - X(1);
    ref_eff = ref;
    ref_eff(1) = X(1) + track_scale * pos_authority * pos_err_raw;
    ref_eff(3) = X(3) + track_scale * (ref(3) - X(3));
    ref_eff(4) = ref(4) * track_scale;

    %% calcLQROut (lqrcontrol.cpp:596)
    u = local_lqr_out(K, Ud, ref_eff, X, p);

    % 执行器饱和：轮毂 ±kWheelMaxTq，关节 ±kJointMaxTq
    u(1:2) = min(max(u(1:2), -p.kWheelMaxTq), p.kWheelMaxTq);
    u(3:4) = min(max(u(3:4), -p.kJointMaxTq), p.kJointMaxTq);

    %% 记录
    L.t(k) = t;
    L.pos(k) = X(1);          L.dpos(k) = X(2);
    L.theta_l(k) = X(5);      L.dtheta_l(k) = X(6);
    L.theta_b(k) = X(9);      L.dtheta_b(k) = X(10);
    L.theta_fdb(k) = avg_theta;
    L.dpos_ref(k) = ref(2);   L.acc_cmd(k) = traj.acc_cmd;
    L.acc_limit(k) = traj.effective_acc_limit;
    L.theta_ffd(k) = theta_ffd;  L.dtheta_ffd(k) = dtheta_ffd;
    L.theta_ref(k) = theta_cmd;  L.theta_trim(k) = theta_trim;
    L.demand(k) = abs(traj.requested_vel - X(2));
    L.demand_scale(k) = demand_scale;
    L.theta_max(k) = theta_max;
    L.pos_authority(k) = pos_authority;
    L.track_scale(k) = track_scale;
    L.pos_err(k) = pos_err_raw;
    L.height_f(k) = height_f;
    L.k_l(k) = k_l;
    L.Tw(k) = u(1);  L.Tb(k) = u(3);
    L.pos_hold(k) = double(pos_hold_active);
    L.requested_vel(k) = traj.requested_vel;
    L.braking(k) = double(braking);

    %% 积分：连续模型 + 零阶保持，一步 RK4
    f = @(x) Ac * x + Bc * u;
    k1 = f(X);
    k2 = f(X + 0.5*dt*k1);
    k3 = f(X + 0.5*dt*k2);
    k4 = f(X + dt*k3);
    X = X + (dt/6) * (k1 + 2*k2 + 2*k3 + k4);

    if any(~isfinite(X)) || abs(X(9)) > pi/2
        % 机体倒下，截断日志
        for i = 1:numel(flds)
            L.(flds{i}) = L.(flds{i})(1:k);
        end
        out = local_pack(L, scen, p, plant, true);
        return;
    end
end

out = local_pack(L, scen, p, plant, false);
end

% ================================================================ 固件函数

function y = local_lim_diff(ref_v, curr_v, max_diff, dt)
% tool.hpp:201 LimDiff
d = ref_v - curr_v;
m = max_diff * dt;
d = min(max(d, -m), m);
y = curr_v + d;
end

function y = local_smoothstep01(x)
% chassis.hpp:867
x = min(max(x, 0), 1);
y = x * x * (3 - 2 * x);
end

function [s, latched] = local_demand_scale(requested_vel, curr_vel, p, latched)
% chassis.hpp CalcThetaFfdDemandScale，带施密特滞回
demand = abs(requested_vel - curr_vel);
if ~latched
    if demand < p.kThetaFfdDemandEnter
        s = 0;
        return;
    end
    latched = true;
elseif demand <= p.kThetaFfdDemandDeadband
    latched = false;
end
full = p.kMaxMovingSpeed * p.kThetaFfdDemandFullRatio;
span = full - p.kThetaFfdDemandDeadband;
if span <= 1e-6
    s = 1;
    return;
end
s = min(max((demand - p.kThetaFfdDemandDeadband) / span, 0), 1);
end

function a = local_dynamic_acc(curr_vel, max_vel, max_acc)
% chassis.hpp CalcDynamicCmdMovingAcc
ratio_min = 0.8;
bounded = max(max_vel, 1e-6);
vr = min(max(abs(curr_vel) / bounded, 0), 1);
a_min = max_acc * ratio_min;
a = a_min + (max_acc - a_min) * cos(pi * 0.5 * vr);
a = min(max(a, a_min), max_acc);
end

function a = local_leglen_acc(height, p, decel)
% chassis.hpp CalcLegLengthScaledMaxCmdMovingAcc / ...DecAcc
h_low = p.kFlightHeight - 0.03;
if decel
    a_low = p.kMaxCmdMovingDecAcc;
else
    a_low = p.kMaxCmdMovingAcc;
end
a_high = p.kAccHighLeg;
h = min(max(height, h_low), p.kCmdHeightMax);
ratio = min(max((h - h_low) / (p.kCmdHeightMax - h_low), 0), 1);
a = a_low - ratio * (a_low - a_high);
end

function traj = local_update_traj(traj, requested_vel, max_vel, height, p, dt)
% chassis.cpp:1101 updateLongitudinalTrajectory
traj.requested_vel = requested_vel;
zero_requested = abs(requested_vel) <= p.kCmdMovingVelEps;
if zero_requested
    traj.requested_vel = 0;
end

target_vel = min(max(traj.requested_vel, -max_vel), max_vel);
last_ref = traj.dpos_ref;

eps_v = p.kCmdMovingVelEps;
same_dir = (target_vel > eps_v && traj.dpos_ref > eps_v) || ...
           (target_vel < -eps_v && traj.dpos_ref < -eps_v);
reducing = zero_requested || ...
           (~same_dir && abs(traj.dpos_ref) > p.kLongTrajRefZeroSnap) || ...
           (same_dir && abs(target_vel) < abs(traj.dpos_ref));

if reducing
    traj.effective_acc_limit = local_leglen_acc(height, p, true);
else
    traj.effective_acc_limit = local_dynamic_acc(traj.dpos_ref, max_vel, ...
        local_leglen_acc(height, p, false));
end

traj.dpos_ref = local_lim_diff(target_vel, traj.dpos_ref, traj.effective_acc_limit, dt);
if zero_requested && abs(traj.dpos_ref) <= p.kLongTrajRefZeroSnap
    traj.dpos_ref = 0;
end
traj.dpos_ref = min(max(traj.dpos_ref, -max_vel), max_vel);

traj.acc_cmd = (traj.dpos_ref - last_ref) / dt;

if zero_requested
    if traj.dpos_ref == 0
        traj.phase = "Hold";
    else
        traj.phase = "BrakeToHold";
    end
elseif ~same_dir && abs(last_ref) > p.kLongTrajRefZeroSnap
    traj.phase = "BrakeToReverse";
else
    traj.phase = "Track";
end
end

function [theta_ffd, dtheta_ffd, scale, theta_max, k_l, gate_latched] = ...
    local_leg_swing_ffd(theta_ffd, height, traj, curr_dpos, p, dt, geom, fw, gate_latched)
% chassis.cpp:989 calcLegSwingFfd
theta_max_leg = fw.theta_max(height);
[scale, gate_latched] = local_demand_scale(traj.requested_vel, curr_dpos, p, gate_latched);
theta_max = theta_max_leg * scale;

% 前馈目标角。两种模型：
%   'firmware' = 固件现在的做法，线性 k(l)*a，k 由 chassis.hpp 的简化式给
%   'exact'    = 用 ffd_geom 的精确质心模型直接求"要 a 就得摆多少度"，
%                含腿质心贡献、h 与 l 的区分、静态质心偏置，不做线性化
if strcmp(p.FfdModel, 'exact')
    th_want = geom.theta_req(height, traj.acc_cmd);
    if p.kFfdSubtractStatic
        % 静态平衡角由 theta_trim_ 负责，前馈只出"因加速而多要的那部分"
        th_want = th_want - geom.theta_static(height);
    end
    % 等效 k 只为记录/判据用
    if abs(traj.acc_cmd) > 1e-6
        k_l = th_want / traj.acc_cmd;
    else
        k_l = geom.k_lin(height);
    end
    th_want = th_want * p.kThetaFfdCalibScaleExact;
else
    k_l = fw.k(height);
    th_want = k_l * traj.acc_cmd;
end

if theta_max <= 1e-4
    theta_ffd = local_lim_diff(0, theta_ffd, p.kPitchMaxDAng, dt);
    dtheta_ffd = 0;
    return;
end

target = min(max(th_want, -theta_max), theta_max);
tau = max(fw.tau(height), dt);
alpha = dt / tau;
err = target - theta_ffd;
theta_ffd = theta_ffd + alpha * err;
theta_ffd = min(max(theta_ffd, -theta_max), theta_max);
dtheta_ffd = err / tau;
end

function u = local_lqr_out(K, Ud, ref, X, p)
% lqrcontrol.cpp:596 calcLQROut，gain 全 1 (Mature/Ctrl)
d = ref - X;
for i = 1:4
    d(i) = min(max(d(i), -p.kLQRMaxError(i)), p.kLQRMaxError(i));
end
u = K * d + Ud;
end

% ================================================================ 指标

function out = local_pack(L, scen, p, plant, fell)
out = struct();
out.name = scen.name;
out.log = L;
out.fell = fell;
out.height = scen.height;
out.k_source = plant.k_source;
out.m = ffd_metrics(L, scen, p, fell);
end
