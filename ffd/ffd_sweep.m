function T = ffd_sweep(field, values, p, plant, scen_names, varargin)
%FFD_SWEEP 单参数扫描，返回每个取值下各工况的指标表
%
%   T = ffd_sweep('kThetaFfdMaxLowLeg', deg2rad(8:2:20), p, plant, {'brake','tapW'})
%
%   field  : ffd_params() 中的字段名，也可用 'kThetaFfdMaxLowLeg_deg' 之类的
%            伪字段(见下)自动做单位换算
%   values : 取值向量
%
%   伪字段(方便按度扫描)：
%     kThetaFfdMaxLowLeg_deg, kPosHoldEnterTheta_deg, kThetaTrimMax_deg
%
%   返回 table，列为 value + 各工况的关键指标(工况名作前缀)

ip = inputParser;
ip.addParameter('Height', [], @(x) isempty(x) || isscalar(x));
ip.parse(varargin{:});
opt = ip.Results;

if nargin < 5 || isempty(scen_names)
    scen_names = {'tapW', 'brake', 'reverse', 'cruise'};
end

[real_field, conv] = local_field(field);

rows = cell(numel(values), 1);
for vi = 1:numel(values)
    pp = p;
    pp.(real_field) = conv(values(vi));
    % 覆盖"随腿长插值"的标量时清空对应值表，让标量真正生效
    % (与 ffd_apply 同一规则，否则默认参数下扫 kThetaFfdTau / kThetaFfdCalibScale
    %  会静默无效果 —— 值表仍按腿长插值，把标量覆盖吃掉了)
    if strcmp(real_field, 'kThetaFfdCalibScale') && isfield(pp, 'kThetaFfdCalibValLut')
        pp.kThetaFfdCalibValLut = [];
    elseif strcmp(real_field, 'kThetaFfdTau') && isfield(pp, 'kThetaFfdTauValLut')
        pp.kThetaFfdTauValLut = [];
    end
    if strcmp(real_field, 'kThetaFfdCutoffHeight')
        % 截止高度改了，摆角上限的插值区间跟着变，无需额外处理
    end

    S = ffd_scenarios(pp, scen_names);
    if ~isempty(opt.Height)
        for si = 1:numel(S)
            S(si).height = opt.Height;
        end
    end

    r = struct('value', values(vi));
    for si = 1:numel(S)
        o = ffd_sim(S(si), pp, plant);
        pre = S(si).name;
        r.([pre '_fell'])     = o.m.fell;
        r.([pre '_th_pk'])    = o.m.theta_pk;
        r.([pre '_ffd_pk'])   = o.m.theta_ffd_pk;
        r.([pre '_zc'])       = o.m.zero_cross;
        r.([pre '_settle'])   = o.m.settle_t;
        r.([pre '_dist'])     = o.m.brake_dist;
        r.([pre '_vrmse'])    = o.m.vel_rmse;
        r.([pre '_tb_pk'])    = o.m.theta_b_pk;
        r.([pre '_track_hit']) = double(o.m.track_hit);
        r.([pre '_sat'])      = o.m.sat_ratio;
    end
    rows{vi} = r;
end

T = struct2table(local_cat(rows));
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
