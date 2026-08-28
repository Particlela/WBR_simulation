function p = ffd_apply(p, over)
%FFD_APPLY 把一组候选参数覆盖到参数集上
%
%   p = ffd_apply(ffd_params(), struct('kThetaFfdTau', 0.05, ...
%                                      'kThetaFfdMaxLowLeg_deg', 14))
%
%   字段名带 _deg 后缀时按度给，内部转弧度。字段名写错会直接报错而不是静默
%   新建一个没人读的字段 —— 调参时打错一个字母却看不出效果是最费时间的坑。

if isempty(over)
    return;
end

fn = fieldnames(over);
for i = 1:numel(fn)
    f = fn{i};
    v = over.(f);
    if endsWith(f, '_deg')
        real_f = extractBefore(f, strlength(f) - 3);
        v = v * pi / 180;
    else
        real_f = f;
    end
    if ~isfield(p, real_f)
        error('ffd_apply:unknownField', ...
            '参数 "%s" 不在 ffd_params() 里。检查拼写，或先在 ffd_params.m 里加上。', f);
    end
    % 字符串字段(FfdModel / kThetaFfdMaxMode / kThetaFfdSwingMassMode 这些"选形状"
    % 的开关)不做尺寸检查：'cutoff' 与 'flat' 长度本来就不同，按数值的尺寸规则去
    % 卡它会误报。类型必须与原字段一致，免得把字符串塞进数值参数里。
    if ischar(v) || isstring(v)
        if ~(ischar(p.(real_f)) || isstring(p.(real_f)))
            error('ffd_apply:badType', '参数 "%s" 是数值参数，不能给字符串。', f);
        end
    elseif ~isscalar(v) && ~isequal(size(v), size(p.(real_f)))
        error('ffd_apply:badSize', '参数 "%s" 尺寸不对。', f);
    end
    p.(real_f) = v;

    % 覆盖"随腿长插值"的标量时，同步清空对应值表，否则 ffd_k_ffd / ffd_tau_at
    % 仍按值表插值，优化器改的标量会被静默忽略 —— 那是调参时最坑的"改了没效果"。
    if strcmp(real_f, 'kThetaFfdCalibScale') && isfield(p, 'kThetaFfdCalibValLut')
        p.kThetaFfdCalibValLut = [];
    elseif strcmp(real_f, 'kThetaFfdTau') && isfield(p, 'kThetaFfdTauValLut')
        p.kThetaFfdTauValLut = [];
    end
end
end
