function T = ffd_report(outs, p, varargin)
%FFD_REPORT 打印一组工况的验收表，并给出 OK / WARN / BAD 判定
%
%   T = ffd_report(outs, p)                 单独一组
%   T = ffd_report(outs, p, 'Ref', outs0)   与基线对比，多打一列变化量
%   T = ffd_report(outs, p, 'Title', '候选')
%
%   判定依据 HANDLING_TUNING.md 第八节：
%     BAD   摔了 / 刹停后摆角过零 / 到仿真结束没停稳 / 摆角吃到降权门限
%     WARN  机体俯仰 > 2°(磕地风险) / 轮毂饱和占比 > 30% / 前馈没吃满上限的一半
%     OK    其余

ip = inputParser;
ip.addParameter('Ref', {}, @iscell);
ip.addParameter('Title', '', @ischar);
ip.parse(varargin{:});
opt = ip.Results;

has_ref = ~isempty(opt.Ref);

if ~isempty(opt.Title)
    fprintf('--- %s ---\n', opt.Title);
end

hdr = {'工况', '判定', 'th_pk', 'ffd_pk', 'zc', 'settle', 'dist', 'vrmse', ...
       'tb_pk', 'sat', 'trk'};
fprintf('%-10s %-5s %7s %7s %4s %8s %8s %7s %7s %6s %5s', hdr{:});
if has_ref
    fprintf('   %8s %8s', 'd_dist', 'd_th');
end
fprintf('\n');

rows = cell(numel(outs), 1);
for i = 1:numel(outs)
    o = outs{i};
    m = o.m;
    [verdict, why] = local_verdict(m, p);

    fprintf('%-10s %-5s %7.2f %7.2f %4s %8s %8s %7.3f %7.2f %6.2f %5d', ...
        o.name, verdict, m.theta_pk, m.theta_ffd_pk, ...
        local_n(m.zero_cross), local_n(m.settle_t), local_n(m.brake_dist), ...
        m.vel_rmse, m.theta_b_pk, m.sat_ratio, m.track_hit);

    r = struct('scen', string(o.name), 'verdict', string(verdict), ...
        'th_pk', m.theta_pk, 'ffd_pk', m.theta_ffd_pk, ...
        'zc', m.zero_cross, 'settle', m.settle_t, 'dist', m.brake_dist, ...
        'vrmse', m.vel_rmse, 'tb_pk', m.theta_b_pk, 'sat', m.sat_ratio, ...
        'track_hit', double(m.track_hit), 'fell', double(m.fell), ...
        'why', string(why));

    if has_ref
        m0 = opt.Ref{i}.m;
        fprintf('   %8s %+8.2f', local_n(m.brake_dist - m0.brake_dist), ...
            m.theta_pk - m0.theta_pk);
        r.d_dist = m.brake_dist - m0.brake_dist;
        r.d_th_pk = m.theta_pk - m0.theta_pk;
    end
    fprintf('\n');

    if ~isempty(why)
        fprintf('%12s%s\n', '', why);
    end
    rows{i} = r;
end
fprintf('\n');

T = struct2table(local_cat(rows));
end

% ---------------------------------------------------------------- helpers

function [v, why] = local_verdict(m, p)
bad = {};
warn = {};

if m.fell
    bad{end+1} = '摔了';
end

% 刹停振荡：文档第八节 3 的目标是 0 次。1 次是小幅回弹，2 次起才算真振荡。
if ~isnan(m.zero_cross)
    if m.zero_cross >= 2
        bad{end+1} = sprintf('刹停后摆角过零 %d 次(振荡)', m.zero_cross);
    elseif m.zero_cross == 1
        warn{end+1} = '刹停后摆角回弹 1 次';
    end
end
if ~isnan(m.brake_start_t) && isnan(m.settle_t)
    bad{end+1} = '到仿真结束没停稳';
end

% 降权门限：总摆角(前馈 + LQR 跟踪速度参考自己摆的)逼近 kLegSwingTrackStartTheta。
% 轻微擦到只是提示，掉到 0.9 以下说明位置/横滚参考已被明显削弱。
if m.track_hit
    msg = sprintf('摆角擦到降权门限(%.0f°), track_scale 最低 %.3f', ...
        rad2deg(p.kLegSwingTrackStartTheta), m.track_min);
    if m.track_min < 0.90
        bad{end+1} = msg;
    else
        warn{end+1} = msg;
    end
end

if m.theta_b_pk > 2.0
    warn{end+1} = sprintf('机体俯仰峰值 %.1f°(磕地风险)', m.theta_b_pk);
end
if m.sat_ratio > 0.30
    warn{end+1} = sprintf('轮毂饱和 %.0f%% 的时间', m.sat_ratio * 100);
end

% 前馈没吃满上限。仅在闸门确实开过时才算问题 —— 巡航工况闸门本来就该接近 0，
% 前馈不动是设计意图，不是缺陷。
th_cap = rad2deg(p.kThetaFfdMaxLowLeg);
if th_cap > 1e-3 && m.demand_scale_pk > 0.99 && m.theta_ffd_pk < 0.5 * th_cap
    warn{end+1} = sprintf('闸门全开但前馈只用到上限的 %.0f%%，上限形同虚设', ...
        100 * m.theta_ffd_pk / th_cap);
end

if ~isempty(bad)
    v = 'BAD';
    why = strjoin(bad, '; ');
elseif ~isempty(warn)
    v = 'WARN';
    why = strjoin(warn, '; ');
else
    v = 'OK';
    why = '';
end
end

function s = local_n(x)
if isnan(x)
    s = '-';
else
    s = sprintf('%.3g', x);
end
end

function s = local_cat(rows)
s = rows{1};
for i = 2:numel(rows)
    s(i) = rows{i};
end
end
