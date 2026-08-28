function [outs, p, plant] = ffd_run(over, varargin)
%FFD_RUN 一行跑一组参数：覆盖参数 -> 跑工况 -> 返回结果
%
%   [outs, p] = ffd_run(struct('kThetaFfdTau', 0.05))
%   outs = ffd_run([], 'Scens', {'brake'}, 'KSource', 'truth', 'Height', 0.15)
%
%   over    : 参数覆盖 struct，字段名同 ffd_params()，可带 _deg 后缀。[] 表示用基线
%   'Scens' : 工况名 cell，默认全部
%   'KSource': 'hpp_raw'(默认, 板子现状) / 'truth' / 'hpp_norm'
%   'Height': 覆盖所有工况的腿长
%   'Trim'  : 是否启用 theta_trim_ 慢积分，默认 false
%   'Plant' : 已构造好的 plant，避免反复读表(扫描时用)
%
%   返回 outs 为 cell，每个元素含 .name .log .m，可直接喂给 ffd_report / ffd_plot2。

ip = inputParser;
ip.addParameter('Scens', {}, @iscell);
ip.addParameter('KSource', 'hpp_raw', @ischar);
ip.addParameter('Height', [], @(x) isempty(x) || isscalar(x));
ip.addParameter('Trim', false, @islogical);
ip.addParameter('Plant', [], @(x) isempty(x) || isstruct(x));
ip.parse(varargin{:});
opt = ip.Results;

p = ffd_apply(ffd_params(), over);

plant = opt.Plant;
if isempty(plant)
    plant = ffd_plant('KSource', opt.KSource);
end

S = ffd_scenarios(p, opt.Scens);
if ~isempty(opt.Height)
    for i = 1:numel(S)
        S(i).height = opt.Height;
        S(i).height0 = opt.Height;
    end
end

outs = cell(numel(S), 1);
for i = 1:numel(S)
    outs{i} = ffd_sim(S(i), p, plant, 'Trim', opt.Trim);
end
end
