function T = ffd_sweep2d(f1, v1, f2, v2, p, plant, scen_name, varargin)
%FFD_SWEEP2D 两参数联合扫描
%
%   摆角上限 kThetaFfdMaxLowLeg 与标定系数 kThetaFfdCalibScale 不是独立的：
%   前馈目标 = Bound(k(l)*acc_cmd, ±theta_max)，谁小谁说话。单参数扫描会因为
%   另一个参数把结果夹住而看起来"无效"，必须联合扫描才能看清哪一边在起作用。
%
%   T = ffd_sweep2d('kThetaFfdMaxLowLeg_deg', 6:2:20, ...
%                   'kThetaFfdCalibScale', [0.2 0.4 0.6 1.0], p, plant, 'brake')

ip = inputParser;
ip.addParameter('Height', [], @(x) isempty(x) || isscalar(x));
ip.parse(varargin{:});
opt = ip.Results;

[rf1, c1] = local_field(f1);
[rf2, c2] = local_field(f2);

rows = {};
for i = 1:numel(v1)
    for j = 1:numel(v2)
        pp = p;
        pp.(rf1) = c1(v1(i));
        pp.(rf2) = c2(v2(j));
        % 扫到"随腿长插值"的标量时清空对应值表，让标量真正生效(同 ffd_sweep)
        if strcmp(rf1, 'kThetaFfdCalibScale') && isfield(pp, 'kThetaFfdCalibValLut')
            pp.kThetaFfdCalibValLut = [];
        elseif strcmp(rf2, 'kThetaFfdCalibScale') && isfield(pp, 'kThetaFfdCalibValLut')
            pp.kThetaFfdCalibValLut = [];
        end
        if strcmp(rf1, 'kThetaFfdTau') && isfield(pp, 'kThetaFfdTauValLut')
            pp.kThetaFfdTauValLut = [];
        elseif strcmp(rf2, 'kThetaFfdTau') && isfield(pp, 'kThetaFfdTauValLut')
            pp.kThetaFfdTauValLut = [];
        end

        S = ffd_scenarios(pp, {scen_name});
        if ~isempty(opt.Height)
            S(1).height = opt.Height;
            S(1).height0 = opt.Height;
        end
        o = ffd_sim(S(1), pp, plant);

        % 哪一侧在限制前馈：k(l)*a 还是 theta_max
        % 注意不能用 max|acc_cmd|：dpos_ref 在 kLongTrajRefZeroSnap 处被直接
        % 归零，会产生一个 kLongTrajRefZeroSnap/dt = 30 m/s^2 的单 tick 尖峰。
        % 该尖峰被 tau 滤波器吃掉(只让 theta_ffd 动 0.03°)，但会污染这里的判据，
        % 故取持续加速度(99 分位)。
        k_used = median(o.log.k_l);
        a_sus = prctile(abs(o.log.acc_cmd), 99);
        want = rad2deg(k_used * a_sus);
        cap = rad2deg(max(o.log.theta_max));
        if want <= cap + 1e-6
            binding = "k*a";
        else
            binding = "theta_max";
        end

        rows{end+1} = struct( ...
            'v1', v1(i), 'v2', v2(j), ...
            'want_deg', want, 'cap_deg', cap, 'binding', binding, ...
            'ffd_pk', o.m.theta_ffd_pk, 'th_pk', o.m.theta_pk, ...
            'zc', o.m.zero_cross, 'settle', o.m.settle_t, ...
            'dist', o.m.brake_dist, 'tb_pk', o.m.theta_b_pk, ...
            'track_hit', double(o.m.track_hit), 'fell', double(o.m.fell)); %#ok<AGROW>
    end
end

T = struct2table(local_cat(rows));
T.Properties.VariableNames{1} = matlab.lang.makeValidName(f1);
T.Properties.VariableNames{2} = matlab.lang.makeValidName(f2);
end

function [f, conv] = local_field(field)
if endsWith(field, '_deg')
    f = extractBefore(field, strlength(field) - 3);
    conv = @(x) x * pi / 180;
else
    f = field;
    conv = @(x) x;
end
end

function s = local_cat(rows)
s = rows{1};
for i = 2:numel(rows)
    s(i) = rows{i};
end
end
