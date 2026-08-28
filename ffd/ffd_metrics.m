function m = ffd_metrics(L, scen, p, fell)
%FFD_METRICS 把一次仿真折算成对应 HANDLING_TUNING.md 第八节验收项的标量指标
%
%   zero_cross    刹停后 theta_fdb 过零次数。文档第八节 3：目标从 1-2 次降到 0
%   theta_pk      峰值实测摆角(deg)，与"好车摆 20° 左右"以及翻倒余量对照
%   theta_ffd_pk  峰值前馈摆角(deg)，即 CalcThetaFfdMax 钳位是否吃满
%   settle_t      刹停到 |dpos|<0.05 且 |theta_fdb|<1° 的时间(s)
%   brake_dist    从松手到停稳的滑行距离(m)
%   vel_rmse      速度跟踪 RMSE(m/s)，只统计非刹停段
%   track_hit     leg_swing_track_scale_ 是否被触发(应恒为 1)
%   theta_b_pk    峰值机体俯仰(deg)，磕地风险的间接指标
%   sat_ratio     轮毂力矩饱和占比
%   acc_achieved  实测做出来的加速度(m/s^2)，最小二乘斜率；段短于 0.4s 判 NaN
%   dec_achieved  同上，减速侧
%   theta_b_rms   加减速全程机体俯仰 RMS(deg)，"保持车身平"的直接度量
%   hip_z_ripple  髋关节垂直高度的波动(m)，腿长未按 /cos 补偿时车身会下坐

m = struct();
m.fell = fell;

if isempty(L.t)
    m = local_nan(m);
    return;
end

dt = p.kCtrlPeriod;
theta = L.theta_fdb;

%% 峰值
m.theta_pk       = rad2deg(max(abs(theta)));
m.theta_ffd_pk   = rad2deg(max(abs(L.theta_ffd)));
m.theta_ref_pk   = rad2deg(max(abs(L.theta_ref)));
m.theta_b_pk     = rad2deg(max(abs(L.theta_b)));
m.acc_cmd_pk     = max(abs(L.acc_cmd));
m.demand_scale_pk = max(L.demand_scale);
m.track_min      = min(L.track_scale);
m.track_hit      = m.track_min < 0.999;
m.sat_ratio      = mean(abs(L.Tw) >= p.kWheelMaxTq - 1e-6);
m.pos_drift      = L.pos(end) - L.pos(1);

%% 刹停段：最后一次由非零指令转为零指令之后
brake_i = local_brake_start(L, p);
m.brake_start_t = NaN;
m.zero_cross = NaN;
m.settle_t = NaN;
m.brake_dist = NaN;
m.theta_pk_brake = NaN;

if ~isnan(brake_i)
    m.brake_start_t = L.t(brake_i);
    seg = brake_i:numel(L.t);
    th = theta(seg);
    v  = L.dpos(seg);

    m.theta_pk_brake = rad2deg(max(abs(th)));
    m.brake_dist = L.pos(end) - L.pos(brake_i);

    % 过零计数：从"刹停方向摆角的极值"之后开始数。
    %
    % 减速要求腿朝行进方向的反侧摆(前进刹车 -> theta 负)，所以极值之前的换向是
    % 指令要求的：短按 W 松手时腿必须从"加速后摆"翻到"减速前摆"，必然过零一次，
    % 那不是振荡。极值之后腿本该单调回中，此时再穿越才是真的来回晃。
    %
    % 门限取 1°，与 settle_t 的 |theta|<1° 判据一致 —— 已经算停稳的幅度不该
    % 同时被算成振荡。
    brake_dir = -sign(L.dpos(brake_i));
    if brake_dir == 0, brake_dir = 1; end
    [ext, pk_i] = max(brake_dir * th);
    if ext < deg2rad(2.0)
        pk_i = 1;   % 压根没往刹停方向摆起来，从头数
    end
    thres = deg2rad(1.0);
    sgn = 0;
    cross = 0;
    for i = pk_i:numel(th)
        if th(i) > thres
            s = 1;
        elseif th(i) < -thres
            s = -1;
        else
            s = 0;
        end
        if s ~= 0
            if sgn ~= 0 && s ~= sgn
                cross = cross + 1;
            end
            sgn = s;
        end
    end
    m.zero_cross = cross;

    % 稳定时刻：之后一直满足 |v|<0.05 且 |theta|<1°
    ok = abs(v) < 0.05 & abs(th) < deg2rad(1.0);
    idx = find(~ok);
    if isempty(idx)
        m.settle_t = 0;
    elseif idx(end) < numel(ok)
        m.settle_t = (idx(end) + 1 - 1) * dt;
    else
        m.settle_t = NaN;   % 到仿真结束仍未稳
    end
end

%% 速度跟踪：排除刹停段(刹停段位置权限被放开，跟踪误差没有意义)
if isnan(brake_i)
    trk = 1:numel(L.t);
else
    trk = 1:max(brake_i-1, 1);
end
e = L.dpos(trk) - L.dpos_ref(trk);
m.vel_rmse = sqrt(mean(e.^2));
m.vel_max_err = max(abs(e));

%% 实际达到的加速度与减速度
% 优化的目标是"我要 2.2 m/s² 的加速度，车能不能真给出来"，所以要量实测的
% dpos 斜率，而不是指令 acc_cmd —— 后者是规划器自己写的，永远等于上限。
%
% 判据为参考速度确实在变的那些 tick，取其中最长的一段连续区间做最小二乘。
if numel(L.dpos) > 20
    a = gradient(L.dpos, dt);
    m.acc_actual_pk = max(abs(a));

    % 用最小二乘拟合 dpos-t 的斜率，而不是瞬时斜率的中位数/峰值。
    % 原因：前馈起摆时车速会先冲一下再回落，瞬时斜率的峰值和中位数都会把这个
    % 超调算成"达到了很高的加速度"，于是优化器会去追求超调 —— 明明把
    % kMaxCmdMovingAcc 调低了，报告出来的加速度反而更高。整段最小二乘斜率
    % 等价于 Δv/Δt，超调冲上去又落回来会自然抵消，才是诚实的"实际加速度"。
    ramping = abs(L.acc_cmd) > 0.2;
    acc_seg = ramping & (L.acc_cmd .* L.dpos_ref > 0);   % 同向 = 在加速
    dec_seg = ramping & (L.acc_cmd .* L.dpos_ref < 0);   % 反向 = 在减速
    % 段太短的不算：短按 W 只有 0.3 s 的斜坡，那段里车速主要在做阶跃超调，
    % 拟合出来的斜率会明显高于指令上限(实测能到 3.7 而上限只有 2.2)，那不是
    % "车能给出的加速度"，只是瞬态冲过头。至少要有 0.4 s 才当作可信的持续加速。
    min_dur = 0.4;
    m.acc_achieved = local_slope(L.t, L.dpos, acc_seg, min_dur);
    m.dec_achieved = local_slope(L.t, L.dpos, dec_seg, min_dur);

    % 车身平整度：加减速全程的机体俯仰 RMS。/cos 保持车身平的目标就是压这一项。
    act = ramping;
    if any(act)
        m.theta_b_rms = rad2deg(sqrt(mean(L.theta_b(act).^2)));
    else
        m.theta_b_rms = rad2deg(sqrt(mean(L.theta_b.^2)));
    end
    % 髋关节垂直高度的波动(m)。摆腿时若腿长不按 /cos 补偿，车身会往下坐。
    m.hip_z_ripple = std(L.height_f ./ max(cos(L.theta_fdb), 0.2) .* cos(L.theta_fdb));
else
    m.acc_actual_pk = NaN;
    m.acc_achieved = NaN;
    m.dec_achieved = NaN;
    m.theta_b_rms = NaN;
    m.hip_z_ripple = NaN;
end

%% 前馈标定核对：稳态 theta_ffd 与 k(l)*acc_cmd 的比值
big = abs(L.acc_cmd) > 0.5 & L.demand_scale > 0.99;
if any(big)
    want = L.k_l(big) .* L.acc_cmd(big);
    got = L.theta_ffd(big);
    good = abs(want) > deg2rad(0.5);
    if any(good)
        m.ffd_follow_ratio = median(got(good) ./ want(good));
    else
        m.ffd_follow_ratio = NaN;
    end
else
    m.ffd_follow_ratio = NaN;
end
end

function i = local_brake_start(L, p)
% requested_vel 由非零变零、且此前车速可观的时刻 = "松手刹车"起点
zero_req = abs(L.requested_vel) <= p.kCmdMovingVelEps;
d = diff([false; zero_req]);
idx = find(d == 1);
i = NaN;
for k = 1:numel(idx)
    if idx(k) > 1 && abs(L.dpos(idx(k)-1)) > 0.3
        i = idx(k);
        break;
    end
end
end

function v = local_slope(t, y, mask, min_dur)
%LOCAL_SLOPE mask 选中的那段里 y 对 t 的最小二乘斜率的绝对值
%
% 只取 mask 中最长的一段连续区间。整个仿真里加速段可能出现多次(比如 tapW 松手
% 后又推)，把它们混在一起拟合会得到没有物理意义的平均斜率。
% 区间短于 min_dur 秒的返回 NaN —— 瞬态超调不能当持续加速度用。
if nargin < 4, min_dur = 0; end
if isempty(y) || ~any(mask)
    v = NaN;
    return;
end
[i0, i1] = local_longest_run(mask);
if i1 - i0 < 5 || (t(i1) - t(i0)) < min_dur
    v = NaN;
    return;
end
tt = t(i0:i1);
yy = y(i0:i1);
tt = tt(:) - mean(tt);
yy = yy(:) - mean(yy);
den = sum(tt.^2);
if den <= 0
    v = NaN;
else
    v = abs(sum(tt .* yy) / den);
end
end

function [i0, i1] = local_longest_run(mask)
mask = mask(:)';
d = diff([false, mask, false]);
s = find(d == 1);
e = find(d == -1) - 1;
[~, k] = max(e - s);
i0 = s(k);
i1 = e(k);
end

function m = local_nan(m)
f = {'theta_pk','theta_ffd_pk','theta_ref_pk','theta_b_pk','acc_cmd_pk', ...
     'demand_scale_pk','track_min','sat_ratio','pos_drift','brake_start_t', ...
     'zero_cross','settle_t','brake_dist','theta_pk_brake','vel_rmse', ...
     'vel_max_err','acc_actual_pk','ffd_follow_ratio', ...
     'acc_achieved','dec_achieved','theta_b_rms','hip_z_ripple'};
for i = 1:numel(f)
    m.(f{i}) = NaN;
end
m.track_hit = false;
end
