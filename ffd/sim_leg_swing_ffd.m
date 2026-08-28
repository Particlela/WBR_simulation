%% 腿摆角(摆腿)加减速前馈仿真 —— 用于寻找加减速相关参数
%
% 逐 tick 复刻固件 Mature/Ctrl 分支的整条链路：
%   updateLongitudinalTrajectory -> acc_cmd -> calcLegSwingFfd
%   -> theta 参考钳位 -> pos hold / pos_authority_ -> applyLegSwingRefLimit
%   -> calcLQROut
% 被控对象与 LQR 增益表取自 ../data/AB_scan_leglength.mat
% (由 ../function/lqr_fit.m 生成的同一套 A_L/B_L/K)，与本工程整车参数自洽。
%
% 用法：
%   run('sim_leg_swing_ffd.m')
% 结果图与 csv 写到 ../output/，全部结果存到 ../data/ffd_sim_results.mat。
%
% 参数改 ffd_params.m，工况改 ffd_scenarios.m。
% 本脚本是"一次跑完全部扫描"的批处理，适合改完模型后做全面回归。
% 手动调参请用 ffd_tune.m(分节脚本，改一个参数立刻看结果)。
%
% ============================ 两个前置事实 ============================
%
% (1) 本工程的 lqr_fit.m 用 fit(...,'Normalize','off') 生成 wholebody.hpp，
%     与固件 multiPoly33Val 的求值口径一致，所以 'hpp_raw' 与 'truth' 几乎相同
%     (只差 poly33 拟合残差 ~1e-3)。KSource 开关仍保留，两版都跑一遍做交叉验证。
%
% (2) kThetaFfdCalibScale 表 / kThetaFfdTau 表是源工程在满弹机器上标定的结果，
%     本工程机械参数已变(g=9.8, m_b=20, m_w=0.3, m_l=2.0)，这两个表**必须**用
%     ffd_tune.m 第 2 节的 CAND 重新扫过才能搬上板子。下表只是重新调参的起点。

clear; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
cd(here);
proj = fileparts(here);
out_dir = fullfile(proj, 'output');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

p = ffd_params();
fw = ffd_fw(p);

fprintf('=============== 腿摆角前馈仿真 ===============\n');
fprintf('腿长上限 kThetaFfdMaxLowLeg = %.1f deg @ h=%.2f, 截止 %.2f m\n', ...
    rad2deg(p.kThetaFfdMaxLowLeg), p.kCmdHeightMin, p.kThetaFfdCutoffHeight);
fprintf('tau = %.3f s, calib = %.4f, 闸门死区 %.2f m/s, 满标比 %.2f (=%.2f m/s)\n', ...
    p.kThetaFfdTau, p.kThetaFfdCalibScale, p.kThetaFfdDemandDeadband, ...
    p.kThetaFfdDemandFullRatio, p.kMaxMovingSpeed * p.kThetaFfdDemandFullRatio);
fprintf('加/减速度 = %.2f / %.2f m/s^2\n\n', p.kMaxCmdMovingAcc, p.kMaxCmdMovingDecAcc);

%% ---------- 0. k(l) 与摆角上限速查表（对应 README 第二节的两张表） ----------
fprintf('--- k(l) 与摆角上限 ---\n');
fprintf('%6s %8s %10s %10s %12s %10s\n', 'l', 'H(m)', 'k_phys', 'k_used', 'th_max(deg)', 'a@th_max');
for l = [0.12 0.13 0.15 0.18 0.20 0.22]
    H = fw.cog_h(l);
    lm = p.kWheelMass + p.kLegMass;
    M = p.kBodyMass + 2*lm;
    k_phys = H * M / (p.kGravAcc * p.kBodyMass * l);
    k_used = fw.k(l);
    tm = fw.theta_max(l);
    a_at = NaN;
    if k_used > 0, a_at = tm / k_used; end
    fprintf('%6.2f %8.3f %10.3f %10.3f %12.2f %10.2f\n', l, H, k_phys, k_used, rad2deg(tm), a_at);
end
fprintf('\n');

%% ---------- 1. 两种增益来源下跑全部工况 ----------
sources = {'hpp_raw', 'truth'};
results = struct();
for si = 1:numel(sources)
    src = sources{si};
    plant = ffd_plant('KSource', src);
    S = ffd_scenarios(p);
    outs = cell(numel(S), 1);
    for i = 1:numel(S)
        outs{i} = ffd_sim(S(i), p, plant);
    end
    ffd_report(outs, p, 'Title', sprintf('基线工况 (KSource = %s)', src));
    results.(src) = outs;
end

%% ---------- 2. 主参数扫描（默认在板子口径 hpp_raw 增益下） ----------
plant_raw = ffd_plant('KSource', 'hpp_raw');
sweeps = struct('field', {}, 'values', {}, 'label', {}, 'scens', {});

sweeps(end+1) = local_sw('kThetaFfdMaxLowLeg_deg', 6:2:20, ...
    '摆角上限 (主调参旋钮)', {'tapW','brake','reverse'});
sweeps(end+1) = local_sw('kThetaFfdTau', [0.02 0.03 0.05 0.07 0.10 0.15], ...
    '前馈滤波时间常数', {'tapW','brake','reverse'});
sweeps(end+1) = local_sw('kThetaFfdCalibScale', [0.20 0.30 0.40 0.55 0.70 1.00], ...
    'k(l) 标定系数', {'tapW','brake','reverse'});
sweeps(end+1) = local_sw('kThetaFfdDemandDeadband', [0.05 0.10 0.15 0.25 0.40], ...
    '闸门死区', {'brake','cruise'});
sweeps(end+1) = local_sw('kThetaFfdDemandFullRatio', [0.20 0.35 0.50 0.65 0.80], ...
    '闸门满标比例', {'tapW','brake','cruise'});
sweeps(end+1) = local_sw('kMaxCmdMovingDecAcc', [1.5 2.0 2.5 3.0 3.5], ...
    '减速度上限', {'brake','reverse'});
sweeps(end+1) = local_sw('kMaxCmdMovingAcc', [1.4 1.8 2.2 2.6 3.0], ...
    '加速度上限', {'tapW','holdW'});
sweeps(end+1) = local_sw('kPosHoldEnterTheta_deg', [4 6 10 15 20], ...
    '锁位置的摆角门限', {'brake','backBrake'});
sweeps(end+1) = local_sw('kPosAuthorityUpRate', [1.0 2.0 3.0 4.0 8.0], ...
    '位置权限恢复速率', {'brake','backBrake'});
sweeps(end+1) = local_sw('kLongTrajPosHoldEnterSpeed', [0.08 0.12 0.18 0.25], ...
    '锁位置的速度门限', {'brake','backBrake'});

sweep_tables = struct();
for i = 1:numel(sweeps)
    sw = sweeps(i);
    fprintf('--- 扫描 %s : %s ---\n', sw.field, sw.label);
    T = ffd_sweep(sw.field, sw.values, p, plant_raw, sw.scens);
    disp(T);
    key = matlab.lang.makeValidName(sw.field);
    sweep_tables.(key) = T;
    writetable(T, fullfile(out_dir, sprintf('ffd_sweep_%s.csv', key)));
end

%% ---------- 2b. 摆角上限 × 标定系数 联合扫描 ----------
% 前馈目标 = Bound(k(l)*acc_cmd, ±theta_max)，两者取小。单参数扫描时另一个
% 参数会把结果夹住，看起来"改了没用"，必须联合扫才能看清是谁在限制。
fprintf('--- 联合扫描: 摆角上限 x 标定系数 (刹停) ---\n');
T_2d = ffd_sweep2d('kThetaFfdMaxLowLeg_deg', [8 12 16 20 25], ...
                   'kThetaFfdCalibScale', [0.20 0.40 0.60 1.00], ...
                   p, plant_raw, 'brake');
disp(T_2d);
writetable(T_2d, fullfile(out_dir, 'ffd_sweep2d_max_calib.csv'));

fprintf('--- 联合扫描: 摆角上限 x 标定系数 (短按 W) ---\n');
T_2d_tap = ffd_sweep2d('kThetaFfdMaxLowLeg_deg', [8 12 16 20 25], ...
                       'kThetaFfdCalibScale', [0.20 0.40 0.60 1.00], ...
                       p, plant_raw, 'tapW');
disp(T_2d_tap);
writetable(T_2d_tap, fullfile(out_dir, 'ffd_sweep2d_max_calib_tapW.csv'));

%% ---------- 3. 腿长扫描 ----------
fprintf('--- 腿长扫描 (刹停) ---\n');
hs = [0.12 0.14 0.16 0.18 0.20 0.22 0.24];
rows = cell(numel(hs), 1);
for i = 1:numel(hs)
    S = ffd_scenarios(p, {'brake'});
    S(1).height = hs(i);
    S(1).height0 = hs(i);
    o = ffd_sim(S(1), p, plant_raw);
    rows{i} = struct('height', hs(i), 'th_max_deg', rad2deg(fw.theta_max(hs(i))), ...
        'acc_limit', o.log.acc_limit(end), 'th_pk', o.m.theta_pk, ...
        'ffd_pk', o.m.theta_ffd_pk, 'zc', o.m.zero_cross, ...
        'settle', o.m.settle_t, 'dist', o.m.brake_dist, ...
        'tb_pk', o.m.theta_b_pk, 'fell', o.m.fell);
end
T_leglen = struct2table(local_cat(rows));
disp(T_leglen);
writetable(T_leglen, fullfile(out_dir, 'ffd_sweep_leglen.csv'));

%% ---------- 4. 作图 ----------
ffd_plot(results, out_dir, p);

fprintf('\n完成。图与 csv 在 %s\n', out_dir);

save(fullfile(proj, 'data', 'ffd_sim_results.mat'), ...
    'results', 'sweep_tables', 'T_leglen', 'T_2d', 'T_2d_tap', 'p');

% ------------------------------------------------------------------ helpers
function s = local_sw(f, v, lab, sc)
s = struct('field', f, 'values', v, 'label', lab, 'scens', {sc});
end

function s = local_cat(rows)
s = rows{1};
for i = 2:numel(rows)
    s(i) = rows{i};
end
end
