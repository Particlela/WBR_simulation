function txt = ffd_emit(over)
%FFD_EMIT 把调好的参数打印成 chassis_params.hpp 的写法
%
%   ffd_emit(CAND)
%
%   只打印与 ffd_params() 基线不同的项。角度量按 Deg2Rad(x) 输出，与固件写法一致。

p0 = ffd_params();
p1 = ffd_apply(p0, over);

% 哪些参数在固件里是以角度书写的
deg_fields = {'kThetaFfdMaxLowLeg', 'kPosHoldEnterTheta', 'kThetaTrimMax', ...
              'kLegSwingTrackStartTheta', 'kLegSwingTrackStopTheta', 'kThetaBodyBias'};

fn = fieldnames(p1);
lines = {};
for i = 1:numel(fn)
    f = fn{i};
    a = p0.(f);
    b = p1.(f);
    if isequal(a, b) || ~isscalar(b)
        continue;
    end
    if any(strcmp(f, deg_fields))
        lines{end+1} = sprintf('constexpr float %s = Deg2Rad(%.1ff);   // 原 Deg2Rad(%.1ff)', ...
            f, rad2deg(b), rad2deg(a)); %#ok<AGROW>
    else
        lines{end+1} = sprintf('constexpr float %s = %.6gf;   // 原 %.6g', f, b, a); %#ok<AGROW>
    end
end

if isempty(lines)
    txt = '';
    fprintf('候选参数与 ffd_params.m 基线完全一致，无需改动固件。\n');
    return;
end

fprintf('--- 贴进 chassis_params.hpp ---\n');
fprintf('%s\n', lines{:});
fprintf('\n注意 kThetaFfdCalibScale 在固件里写成 Deg2Rad(23.0f)。它是无量纲标定\n');
fprintf('系数，不是角度；改这一项时建议顺手换成裸浮点数 %.4ff 并注明来源。\n', ...
    p1.kThetaFfdCalibScale);
txt = strjoin(lines, newline);
end
