function f = ffd_plot2(a, b, p, varargin)
%FFD_PLOT2 两组参数逐工况对比，一行一个工况
%
%   ffd_plot2(base_outs, cand_outs, p)
%   ffd_plot2(base_outs, cand_outs, p, 'Names', {'基线','候选'}, 'Save', 'x.png')
%
%   b 传 {} 时只画一组。列：速度 / 摆角 / 前馈内部量。

ip = inputParser;
ip.addParameter('Names', {'A', 'B'}, @iscell);
ip.addParameter('Save', '', @ischar);
ip.addParameter('Visible', 'on', @ischar);
ip.parse(varargin{:});
opt = ip.Results;

if isempty(b)
    b = cell(size(a));
end
n = numel(a);
cA = [0 0.35 0.85];
cB = [0.85 0.2 0.1];

f = figure('Visible', opt.Visible, 'Position', [80 60 1400 250*n]);
for i = 1:n
    oa = a{i};
    ob = [];
    if ~isempty(b{i}), ob = b{i}; end

    % --- 速度 ---
    subplot(n, 3, (i-1)*3 + 1);
    plot(oa.log.t, oa.log.requested_vel, 'Color', [.65 .65 .65]); hold on;
    plot(oa.log.t, oa.log.dpos_ref, '--', 'Color', cA*0.6, 'LineWidth', 1);
    plot(oa.log.t, oa.log.dpos, 'Color', cA, 'LineWidth', 1.4);
    if ~isempty(ob)
        plot(ob.log.t, ob.log.dpos_ref, '--', 'Color', cB*0.6, 'LineWidth', 1);
        plot(ob.log.t, ob.log.dpos, 'Color', cB, 'LineWidth', 1.4);
    end
    grid on; ylabel('m/s');
    title(sprintf('%s  速度   dist %s / %s', oa.name, ...
        local_n(oa.m.brake_dist), local_m(ob, 'brake_dist')));
    if i == 1
        if isempty(ob)
            legend({'requested', 'ref', opt.Names{1}}, 'Location', 'best');
        else
            legend({'requested', ['ref ' opt.Names{1}], opt.Names{1}, ...
                    ['ref ' opt.Names{2}], opt.Names{2}}, 'Location', 'best');
        end
    end

    % --- 摆角 ---
    subplot(n, 3, (i-1)*3 + 2);
    h = gobjects(0); lg = {};
    h(end+1) = plot(oa.log.t, rad2deg(oa.log.theta_max), ':', 'Color', [.8 .5 0]);
    lg{end+1} = '±th\_max'; hold on;
    plot(oa.log.t, -rad2deg(oa.log.theta_max), ':', 'Color', [.8 .5 0]);
    yl = yline(rad2deg(p.kLegSwingTrackStartTheta), '-.');
    yl.Color = [.5 0 .5];
    h(end+1) = yl; lg{end+1} = '降权门限';
    h(end+1) = plot(oa.log.t, rad2deg(oa.log.theta_fdb), 'Color', cA, 'LineWidth', 1.4);
    lg{end+1} = [opt.Names{1} ' fdb'];
    h(end+1) = plot(oa.log.t, rad2deg(oa.log.theta_ref), '--', 'Color', cA*0.6);
    lg{end+1} = [opt.Names{1} ' ref'];
    if ~isempty(ob)
        h(end+1) = plot(ob.log.t, rad2deg(ob.log.theta_fdb), 'Color', cB, 'LineWidth', 1.4);
        lg{end+1} = [opt.Names{2} ' fdb'];
        h(end+1) = plot(ob.log.t, rad2deg(ob.log.theta_ref), '--', 'Color', cB*0.6);
        lg{end+1} = [opt.Names{2} ' ref'];
    end
    grid on; ylabel('deg');
    title(sprintf('摆角  pk %.1f°/%s  zc %s/%s', oa.m.theta_pk, ...
        local_m(ob, 'theta_pk'), local_n(oa.m.zero_cross), local_m(ob, 'zero_cross')));
    if i == 1, legend(h, lg, 'Location', 'best'); end

    % --- 前馈内部量 ---
    subplot(n, 3, (i-1)*3 + 3);
    h = gobjects(0); lg = {};
    yyaxis left;
    h(end+1) = plot(oa.log.t, rad2deg(oa.log.theta_ffd), '-', 'Color', cA, 'LineWidth', 1.4);
    lg{end+1} = [opt.Names{1} ' ffd']; hold on;
    h(end+1) = plot(oa.log.t, oa.log.acc_cmd, '-', 'Color', [.6 .6 .6]);
    lg{end+1} = 'acc\_cmd';
    if ~isempty(ob)
        h(end+1) = plot(ob.log.t, rad2deg(ob.log.theta_ffd), '-', 'Color', cB, 'LineWidth', 1.4);
        lg{end+1} = [opt.Names{2} ' ffd'];
    end
    ylabel('theta\_ffd(deg) / acc\_cmd');
    yyaxis right;
    h(end+1) = plot(oa.log.t, oa.log.demand_scale, '-', 'LineWidth', 1);
    lg{end+1} = '闸门';
    h(end+1) = plot(oa.log.t, oa.log.pos_authority, '--', 'LineWidth', 1);
    lg{end+1} = 'pos\_auth';
    h(end+1) = plot(oa.log.t, oa.log.track_scale, ':', 'LineWidth', 1.2);
    lg{end+1} = 'track';
    ylabel('0~1'); ylim([-0.05 1.15]);
    grid on;
    title('前馈内部量');
    if i == 1, legend(h, lg, 'Location', 'best'); end
    if i == n, xlabel('t (s)'); end
end

sgtitle(sprintf('th\\_max %.1f°  tau %.3f  calib %.4f  acc %.2f/%.2f  死区 %.2f', ...
    rad2deg(p.kThetaFfdMaxLowLeg), p.kThetaFfdTau, p.kThetaFfdCalibScale, ...
    p.kMaxCmdMovingAcc, p.kMaxCmdMovingDecAcc, p.kThetaFfdDemandDeadband), ...
    'Interpreter', 'tex');

if ~isempty(opt.Save)
    try
        exportgraphics(f, opt.Save, 'Resolution', 130);
    catch
        print(f, opt.Save, '-dpng', '-r130');
    end
    fprintf('图已写出: %s\n', opt.Save);
end
end

function s = local_n(x)
if isempty(x) || isnan(x)
    s = '-';
else
    s = sprintf('%.3g', x);
end
end

function s = local_m(o, f)
if isempty(o)
    s = '-';
else
    s = local_n(o.m.(f));
end
end
