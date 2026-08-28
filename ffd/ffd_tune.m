%% 腿摆角加减速调参台 —— 分节运行 (Ctrl+Enter 逐节跑)
%
% 这是给人手动调参用的脚本。sim_leg_swing_ffd.m 是一次性把所有扫描跑完的批处理，
% 本脚本相反：每节回答一个具体问题，改完一节立刻能看到结果。
%
% 用法：在编辑器里打开，光标放到某一节里按 Ctrl+Enter 只跑那一节。
% 第 0 节必须先跑一次(建 plant，后面各节都复用)。
%
% 改参数的唯一入口是 CAND 结构体(第 2 节)。字段名与固件常量同名，带 _deg 后缀
% 的按度给。写错字段名会直接报错，不会静默无效。
%
% 判定列的含义见 ffd_report.m；BAD/WARN 后面会打印具体原因。

%% 0. 初始化（先跑这一节）
clear; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
cd(here);
PROJ = fileparts(here);
OUT  = fullfile(PROJ, 'output');
if ~exist(OUT, 'dir'), mkdir(OUT); end

% 'hpp_raw' = 读 ../output/wholebody.hpp 的 poly33 系数，按原始腿长求值
%             (本工程 lqr_fit.m 用 'Normalize','off' 拟合，故与 truth 基本一致)
% 'truth'   = dlqr 原始网格(设计意图)
KSRC  = 'hpp_raw';
PLANT = ffd_plant('KSource', KSRC);
P0    = ffd_params();
FW    = ffd_fw(P0);

K012 = PLANT.getK(0.12, 0.12);
fprintf('增益来源 %s   K(1,1)@h=0.12 = %.2f\n', KSRC, K012(1,1));
fprintf('基线: th_max %.1f°  tau %.3f  calib %.4f  acc %.2f/%.2f  死区 %.2f\n\n', ...
    rad2deg(P0.kThetaFfdMaxLowLeg), P0.kThetaFfdTau, P0.kThetaFfdCalibScale, ...
    P0.kMaxCmdMovingAcc, P0.kMaxCmdMovingDecAcc, P0.kThetaFfdDemandDeadband);

%% 1. 基线：现在参数长什么样
BASE = ffd_run([], 'KSource', KSRC, 'Plant', PLANT);
ffd_report(BASE, P0, 'Title', sprintf('基线 (%s)', KSRC));

%% 2. 候选参数 —— 调参就改这一块，然后跑本节
% 只写你想改的字段，其余沿用 ffd_params.m。留空 struct() 就是"当前参数"。
% 注意：随腿长插值的 kThetaFfdCalibScale / kThetaFfdTau 在固件里是表，这里给
% 标量会清空对应表(ffd_apply)，变成"所有腿长同一个值"——单腿长调参时这样最直观。
CAND = struct( ...
    'kThetaFfdMaxMode',      'flat', ...   % 摆角上限形状：flat=常数 18° 被几何上限压
    'kThetaFfdMaxLowLeg_deg', 18.0, ...   % 摆角上限，主旋钮
    'kThetaFfdTau',           0.058, ...  % 前馈滤波，小->跟手但顶机体，大->软
    'kThetaFfdCalibScale',    0.5704, ... % k(l) 标定系数(接近 1 的真无量纲量)
    'kAccHighLeg',            2.0, ...    % 长腿加减速降额下限
    'kThetaFfdDemandDeadband', 0.15, ...  % 闸门关门阈值(下降沿)
    'kThetaFfdDemandEnter',   0.20, ...   % 闸门开门阈值(上升沿)，>Deadband 才有滞回
    'kThetaFfdDemandFullRatio', 0.35, ...
    'kMaxCmdMovingAcc',       2.2, ...
    'kMaxCmdMovingDecAcc',    2.5, ...    % 减速度：小->刹车远，大->摆角大易振
    'kPosHoldEnterTheta_deg', 15.0, ...   % 锁位置的摆角门限，太小会重新引入刹停振荡
    'kPosAuthorityUpRate',    3.0, ...
    'kLongTrajPosHoldEnterSpeed', 0.18);

[CANDO, PC] = ffd_run(CAND, 'KSource', KSRC, 'Plant', PLANT);
ffd_report(CANDO, PC, 'Ref', BASE, 'Title', '候选 vs 基线');
ffd_plot2(BASE, CANDO, PC, 'Names', {'基线', '候选'}, ...
    'Save', fullfile(OUT, 'ffd_tune_compare.png'));

%% 3. 单参数扫描 —— 想知道某个参数往哪边走
% 改 FIELD / VALS / SCENS 三行即可。带 _deg 后缀按度给。
FIELD = 'kMaxCmdMovingDecAcc';
VALS  = [1.5 2.0 2.5 3.0 3.5];
SCENS = {'brake', 'reverse'};

T = ffd_sweep(FIELD, VALS, P0, PLANT, SCENS);
fprintf('--- 扫描 %s ---\n', FIELD);
disp(T);
% 关心的通常就这几列：过零(zc) / 刹停距离(dist) / 摆角峰值(th_pk)
if all(ismember({'brake_zc','brake_dist','brake_th_pk'}, T.Properties.VariableNames))
    disp(T(:, {'value','brake_zc','brake_dist','brake_th_pk','brake_tb_pk'}));
end

%% 4. 双参数联合扫描 —— 摆角上限与标定系数不独立，必须联合看
% 前馈目标 = Bound(k(l)*acc_cmd, ±theta_max)，谁小谁说话。binding 列告诉你
% 现在是哪一边在限制：'theta_max' 说明标定系数再调也没用，'k*a' 说明上限没吃到。
T2 = ffd_sweep2d('kThetaFfdMaxLowLeg_deg', [8 12 16 20 25], ...
                 'kThetaFfdCalibScale',    [0.20 0.40 0.60 1.00], ...
                 P0, PLANT, 'brake');
disp(T2);

%% 5. 腿长扫描 —— 摆角上限随腿长的形状(flat/lerp/cutoff)与刹停表现
HS = [0.12 0.14 0.16 0.18 0.20 0.22];
rows = cell(numel(HS), 1);
for i = 1:numel(HS)
    o = ffd_run(CAND, 'Scens', {'brake'}, 'Height', HS(i), 'Plant', PLANT);
    rows{i} = struct('height', HS(i), ...
        'th_max_deg', rad2deg(FW.theta_max(HS(i))), ...
        'acc_limit', o{1}.log.acc_limit(end), ...
        'th_pk', o{1}.m.theta_pk, 'ffd_pk', o{1}.m.theta_ffd_pk, ...
        'zc', o{1}.m.zero_cross, 'dist', o{1}.m.brake_dist, ...
        'tb_pk', o{1}.m.theta_b_pk, 'fell', double(o{1}.m.fell));
end
TH = struct2table(local_cat(rows));
fprintf('--- 腿长扫描 (候选参数, 刹停) ---\n');
disp(TH);

%% 6. 单工况细看 —— 定位某一次刹停到底哪一步不对
SC = 'brake';
o = ffd_run(CAND, 'Scens', {SC}, 'Plant', PLANT);
ffd_plot2(o, {}, PC, 'Names', {SC});

% 关键时刻的逐 tick 值。刹停起点前后 40 tick，看 acc_cmd / 闸门 / pos_authority
% 交接是否干净。注意 dpos_ref 在 kLongTrajRefZeroSnap(0.03) 处被直接归零，
% 会有一个 0.03/0.001 = 30 m/s² 的单 tick acc_cmd 尖峰，这是固件行为不是仿真 bug：
% tau 滤波器把它吃掉了(theta_ffd 只动 0.03°)，但 dtheta_ffd 会跳一下。
L = o{1}.log;
i0 = find(abs(L.requested_vel) < 1e-6 & abs(L.dpos) > 0.3, 1);
if ~isempty(i0)
    idx = max(1, i0-5) : min(numel(L.t), i0+35);
    fprintf('\n%8s %8s %9s %9s %9s %8s %8s %8s %8s\n', ...
        't', 'dpos', 'dpos_ref', 'acc_cmd', 'th_ffd°', 'gate', 'pos_au', 'Tw', 'Tb');
    for k = idx(1:4:end)
        fprintf('%8.3f %8.3f %9.3f %9.2f %9.2f %8.2f %8.2f %8.2f %8.2f\n', ...
            L.t(k), L.dpos(k), L.dpos_ref(k), L.acc_cmd(k), ...
            rad2deg(L.theta_ffd(k)), L.demand_scale(k), L.pos_authority(k), ...
            L.Tw(k), L.Tb(k));
    end
end

%% 7. 两种增益来源对比 —— 确认结论不是只对某一版成立
for src = {'hpp_raw', 'truth'}
    pl = ffd_plant('KSource', src{1});
    o = ffd_run(CAND, 'KSource', src{1}, 'Plant', pl);
    ffd_report(o, PC, 'Title', sprintf('候选 @ KSource = %s', src{1}));
end

%% 8. 精确几何：看看"该摆多少度"的理论值，以及固件模型偏多少
% ffd_geom 读 ../data/static_params.mat (由 function/param.m 写入)，按精确
% 静力平衡 M*a*z_cog = M*g*x_cog 解出所需摆角，不做小角度近似。
% 这是判断固件前馈标定对不对的标尺。
G = ffd_geom();
fprintf('整车: M=%.3f kg (机体 %.3f + 腿 2x%.3f + 轮 2x%.3f)  R_w=%.3f m\n', ...
    G.M, G.m_b, G.m_l, G.m_w, G.R_w);
% k 的三列口径不同，别混着比：
%   k_exact = 精确几何解出的 dtheta/da
%   k_公式  = 固件公式 H(l)*M/(g*m_swing*l)，不含标定系数 —— 该和 k_exact 比的是它
%   k_固件  = k_公式 * 标定表，固件实际用的值
fprintf('\n%8s %9s %9s %9s %11s %11s %11s %9s\n', ...
    'h(m)', 'k_exact', 'k_公式', 'k_固件', '静态偏角°', 'a2.5精确°', 'a2.5固件°', '几何上限°');
for h = [0.12 0.15 0.18 0.21 0.24 0.28]
    k_fw  = FW.k(h);
    k_raw = FW.k_raw(h);
    fprintf('%8.3f %9.4f %9.4f %9.4f %10.2f° %10.2f° %10.2f° %8.1f°\n', ...
        h, G.k_lin(h), k_raw, k_fw, rad2deg(G.theta_static(h)), ...
        rad2deg(G.theta_req(h, -2.5)), rad2deg(-2.5 * k_fw), ...
        rad2deg(G.th_geom_max(h)));
end
% 读法：ffd_params() 默认 kThetaFfdSwingMassMode='legs'，k_公式(不含标定)应已与
% k_exact 基本重合 —— 分母加了腿质量后二者在 h=0.12~0.32 全程差 <1.2%。
% k_固件 = k_公式 × 标定表，仍是略小于精确值的欠量，上限为常数 18° + 几何上限。
% 要看改前的偏差，把第 0 节的 P0 换成 ffd_params('legacy') 再跑本节。
% 另外 theta_static 仍是固件里没有的量(整车静态重心不在轮轴正上方)，前馈的
% 零点本身是歪的，只能靠 theta_trim_ 慢慢积出来补(±5°、约 10 s 积分器)。

%% 9. 定稿：打印成可以直接贴进固件参数表的形式
ffd_emit(CAND);

% ------------------------------------------------------------------ helpers
function s = local_cat(rows)
s = rows{1};
for i = 2:numel(rows)
    s(i) = rows{i};
end
end
